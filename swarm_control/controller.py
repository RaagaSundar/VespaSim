"""Swarm coordination controller.

Owns the per-tick pipeline:

    truth from contract topics
      -> link graph (comms.py)
      -> per-agent belief refresh (belief.py)
      -> per-agent AgentView   <-- the information boundary
      -> behaviour desired velocity (behaviors/)
      -> degradation ladder wraps it (degradation.py)
      -> AgentCommand out on contract topics

The controller is the only object that holds ground truth, and it holds it for exactly two
legitimate reasons: computing the radio link graph (that is the physics of RF) and feeding the
dashboard's god's-eye view. It never passes truth to a behaviour. Every behaviour input goes
through ``_build_view``, which copies from the belief store, not from ``self._truth``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from .behaviors import Behavior, FlockingBehavior, FormationBehavior
from .belief import BeliefStore
from .comms import LEADER_NODE, CommsModel, LinkGraph
from .contract import (
    NS_PER_S,
    AgentCommand,
    AgentState,
    ContractError,
    Vec3,
    agent_id_from_topic,
    topic_cmd,
    TOPIC_STATE_WILDCARD,
)
from .degradation import DegradationController
from .mission import Mission, Plan
from .transport import Transport
from .view import AgentView, Briefing, CommsState, CommsStatus


class RoutePath:
    """The briefed route as a continuous path, addressed by arc length.

    This replaces per-agent waypoint *indices*, which were a persistent source of bugs. An index
    is discrete shared state that each agent advances independently, so it desynchronises — a
    wide formation cutting a corner leaves its inner agents on a stale index, and the moment
    those agents lose the leader their briefed-track fallback flies them toward a waypoint the
    rest of the swarm passed a minute ago. Every capture heuristic that patches one corner case
    just moves the failure to a different corner.

    Arc length has no such state. An agent's progress is derived from where it *is*, by
    projecting onto the path, so two agents in the same place always agree on where they are in
    the mission — with no radio, and no way to drift apart.
    """

    def __init__(self, points: tuple[Vec3, ...], loop: bool) -> None:
        self.loop = loop and len(points) > 1
        pts = list(points)
        if self.loop:
            pts.append(points[0])
        self._pts = pts
        self._cum = [0.0]
        for a, b in zip(pts, pts[1:]):
            self._cum.append(self._cum[-1] + Vec3(b.x - a.x, b.y - a.y, 0.0).norm_xy())
        self.length = self._cum[-1]

    def _normalize(self, s: float) -> float:
        if self.length <= 0:
            return 0.0
        if self.loop:
            return s % self.length
        return max(0.0, min(self.length, s))

    def point_at(self, s: float) -> Vec3:
        s = self._normalize(s)
        for i in range(len(self._pts) - 1):
            if s <= self._cum[i + 1] or i == len(self._pts) - 2:
                a, b = self._pts[i], self._pts[i + 1]
                seg = self._cum[i + 1] - self._cum[i]
                t = 0.0 if seg <= 1e-9 else (s - self._cum[i]) / seg
                return Vec3(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t)
        return self._pts[-1]

    def tangent_at(self, s: float) -> Vec3:
        s = self._normalize(s)
        for i in range(len(self._pts) - 1):
            if s <= self._cum[i + 1] or i == len(self._pts) - 2:
                a, b = self._pts[i], self._pts[i + 1]
                d = Vec3(b.x - a.x, b.y - a.y, 0.0)
                return d.normalized() if d.norm_xy() > 1e-9 else Vec3(1.0, 0.0, 0.0)
        return Vec3(1.0, 0.0, 0.0)

    def project(self, p: Vec3) -> float:
        """Arc length of the closest point on the path to ``p``."""
        best_s, best_d = 0.0, float("inf")
        for i in range(len(self._pts) - 1):
            a, b = self._pts[i], self._pts[i + 1]
            abx, aby = b.x - a.x, b.y - a.y
            len_sq = abx * abx + aby * aby
            if len_sq < 1e-12:
                continue
            t = ((p.x - a.x) * abx + (p.y - a.y) * aby) / len_sq
            t = max(0.0, min(1.0, t))
            cx, cy = a.x + abx * t, a.y + aby * t
            d = (p.x - cx) ** 2 + (p.y - cy) ** 2
            if d < best_d:
                best_d = d
                best_s = self._cum[i] + math.sqrt(len_sq) * t
        return best_s


class VirtualLeader:
    """The formation reference: a point that flies the briefed path at cruise speed.

    Broadcast from the lead ship's position, so it is a node in the comms graph and can itself
    be jammed — see ``comms.LEADER_NODE``. Note the consequence, which is intentional: when the
    leader enters a jammer its beacon range collapses too, and the whole formation loses its
    anchor on the same tick.
    """

    def __init__(self, path: RoutePath, cruise_speed: float, alt: float) -> None:
        self.path = path
        self.cruise_speed = cruise_speed
        self.alt = alt
        self.s = 0.0
        start = path.point_at(0.0)
        self.position = Vec3(start.x, start.y, alt)
        self.velocity = Vec3()
        self.heading_rad = path.tangent_at(0.0).heading()

    def step(self, dt_s: float, pace: float = 1.0) -> None:
        """Advance the leader. ``pace`` in [0, 1] throttles it back for stragglers."""
        if self.path.length <= 0:
            return
        speed = self.cruise_speed * max(0.0, min(1.0, pace))
        self.s = self.path._normalize(self.s + speed * dt_s)
        p = self.path.point_at(self.s)
        self.position = Vec3(p.x, p.y, self.alt)
        tangent = self.path.tangent_at(self.s)
        self.velocity = tangent * speed
        if speed > 1e-6:
            self.heading_rad = tangent.heading()


@dataclass
class AgentRuntime:
    """Per-agent state owned by the controller. Deliberately mirrors what would live onboard."""

    agent_id: str
    slot_index: int
    belief: BeliefStore
    degradation: DegradationController
    lane_offset: Vec3 = Vec3()
    progress_s: float = 0.0
    """Arc length along the briefed path, derived from position. See ``RoutePath``."""

    last_desired: Vec3 = Vec3()
    last_command: AgentCommand | None = None
    last_status: CommsStatus | None = None
    leader_contact_s: float = float("-inf")
    """Sim time of this agent's last *direct* leader contact. Shared with peers over the
    swarm's own link so they can tell who is better informed — see ``view.py``."""


class SwarmController:
    def __init__(self, transport: Transport, mission: Mission) -> None:
        self.transport = transport
        self.mission = mission
        self.comms = CommsModel(mission.comms, mission.environment.comms_denied_zones)

        self._route = _route_for(mission)
        self.path = RoutePath(self._route, mission.plan.loop)
        # Look far enough ahead to steer smoothly through corners, but not so far that the
        # swarm cuts them: a few seconds of travel is the usual pure-pursuit compromise.
        self.lookahead_m = max(
            mission.plan.waypoint_radius_m, mission.flight.cruise_speed_mps * 2.5
        )
        self.leader = VirtualLeader(
            self.path, mission.flight.cruise_speed_mps, mission.flight.cruise_altitude_m
        )

        self._truth: dict[str, AgentState] = {}
        self._graph = LinkGraph()
        self._now_s = 0.0
        self._stamp_ns = 0
        self.malformed_states = 0

        lanes = _lane_offsets(mission)
        self.agents: dict[str, AgentRuntime] = {}
        for i, aid in enumerate(mission.swarm.agent_ids()):
            self.agents[aid] = AgentRuntime(
                agent_id=aid,
                slot_index=i,
                belief=BeliefStore(aid, mission.comms),
                degradation=DegradationController(aid, mission.comms, mission.flight),
                lane_offset=lanes[i],
            )

        self.behavior_name = mission.behavior.initial
        self.formation_shape = mission.behavior.formation.shape
        self._behaviors: dict[str, Behavior] = {
            "formation": FormationBehavior(
                swarm_size=mission.swarm.size,
                position_gain=mission.behavior.formation.position_gain,
                max_speed_mps=mission.flight.max_speed_mps,
                reanchor_enabled=mission.behavior.formation.reanchor_enabled,
            ),
            "flocking": FlockingBehavior(
                separation_gain=mission.behavior.flocking.separation_gain,
                alignment_gain=mission.behavior.flocking.alignment_gain,
                cohesion_gain=mission.behavior.flocking.cohesion_gain,
                goal_gain=mission.behavior.flocking.goal_gain,
                separation_radius_m=mission.behavior.flocking.separation_radius_m,
                max_speed_mps=mission.flight.max_speed_mps,
            ),
        }

    # --- wiring -----------------------------------------------------------------------

    def attach(self) -> None:
        self.transport.subscribe(TOPIC_STATE_WILDCARD, self._on_state)

    def _on_state(self, topic: str, payload: dict) -> None:
        try:
            state = AgentState.from_dict(payload)
        except ContractError:
            self.malformed_states += 1
            return
        if state.agent_id != agent_id_from_topic(topic):
            self.malformed_states += 1
            return
        if state.agent_id in self.agents:
            self._truth[state.agent_id] = state

    # --- runtime control ---------------------------------------------------------------

    def set_behavior(self, name: str) -> None:
        if name not in self._behaviors:
            raise ValueError(f"unknown behavior {name!r}")
        if name != self.behavior_name:
            self._behaviors[name].reset()
            self.behavior_name = name

    def set_formation_shape(self, shape: str) -> None:
        if shape not in ("line", "wedge", "grid"):
            raise ValueError(f"unknown formation shape {shape!r}")
        self.formation_shape = shape

    # --- main loop ---------------------------------------------------------------------

    async def tick(self, dt_s: float) -> None:
        if not self._truth:
            return
        self._stamp_ns = max(s.stamp_ns for s in self._truth.values())
        self._now_s = self._stamp_ns / NS_PER_S

        positions = {aid: st.position for aid, st in self._truth.items() if st.valid}
        self.leader.step(dt_s, self._leader_pace(positions))
        self._graph = self.comms.build_graph(positions, self.leader.position)

        # Direct leader contact is recorded for every agent before any of them re-anchor, so
        # the provenance comparison below sees a consistent snapshot rather than depending on
        # dictionary iteration order.
        for aid, rt in self.agents.items():
            if self._graph.hears_leader(aid):
                rt.leader_contact_s = self._now_s

        behavior = self._behaviors[self.behavior_name]
        for aid, rt in self.agents.items():
            truth = self._truth.get(aid)
            if truth is None or not truth.valid:
                continue

            fresh_peers = self._graph.agent_peers(aid)
            hears_leader = self._graph.hears_leader(aid)

            # Belief refresh: only from peers the link graph says are reachable. This single
            # filter is what makes jamming propagate into behaviour.
            for peer in fresh_peers:
                peer_state = self._truth.get(peer)
                if peer_state is not None:
                    rt.belief.observe_peer(
                        peer_state, self._now_s, self.agents[peer].leader_contact_s
                    )
            if hears_leader:
                rt.belief.observe_leader(
                    self.leader.position, self.leader.velocity,
                    self.leader.heading_rad, self._now_s,
                )

            radio = self._graph.radio(aid)
            if self.behavior_name == "flocking":
                # Flocking has no leader: any audible peer is a first-class reference.
                has_primary = bool(fresh_peers)
                has_secondary = False
            else:
                has_primary = hears_leader
                # A neighbour only counts as a fallback anchor if it is genuinely better
                # informed than we are; otherwise re-anchoring would close a loop.
                has_secondary = any(
                    self.agents[p].leader_contact_s > rt.leader_contact_s for p in fresh_peers
                )

            status = rt.degradation.update(
                now_s=self._now_s,
                has_primary_reference=has_primary,
                has_secondary_reference=has_secondary,
                has_briefed_fallback=bool(self._route),
                fresh_link_count=len(fresh_peers),
                believed_count=rt.belief.believed_count,
                in_denied_zone=radio.denied,
                zone_id=radio.zone_id,
                effective_range_m=radio.effective_range_m,
            )
            rt.last_status = status

            self._update_progress(rt, truth)
            view = self._build_view(rt, truth, fresh_peers, hears_leader, status, dt_s)

            desired = behavior.desired_velocity(view)
            rt.last_desired = desired
            final = rt.degradation.apply(view, desired, self._now_s)
            cmd = rt.degradation.command(view, final, self._stamp_ns)
            rt.last_command = cmd
            await self.transport.publish(topic_cmd(aid), cmd.as_dict())

    def _leader_pace(self, positions: dict[str, Vec3]) -> float:
        """Throttle the leader so it does not fly away from its own formation.

        Only agents that can currently *hear* the leader are considered. That asymmetry is
        deliberate and physical: a lead ship has no way to know a jammed wingman has fallen
        behind, so it cannot wait for one. Agents it has lost are on their own — which is the
        whole point of the fallback ladder — while the connected formation stays together.
        """
        connected = self._graph.agent_peers(LEADER_NODE) if self._graph.neighbors else set()
        if not connected:
            return 1.0
        depth = self._formation_depth()
        lag = 0.0
        for aid in connected:
            p = positions.get(aid)
            if p is None:
                continue
            behind = Vec3(self.leader.position.x - p.x, self.leader.position.y - p.y, 0.0)
            lag = max(lag, behind.norm_xy())
        slack = depth + 25.0
        if lag <= slack:
            return 1.0
        # Ease off linearly, down to a crawl once the tail is far behind.
        return max(0.15, 1.0 - (lag - slack) / 60.0)

    def _formation_depth(self) -> float:
        """Longitudinal extent of the current formation shape, in metres."""
        from .behaviors import slot_offset

        n = self.mission.swarm.size
        spacing = self.mission.behavior.formation.spacing_m
        return max(
            abs(slot_offset(self.formation_shape, i, spacing, n).x) for i in range(n)
        )

    def _build_view(
        self,
        rt: AgentRuntime,
        truth: AgentState,
        fresh_peers: set[str],
        hears_leader: bool,
        status: CommsStatus,
        dt_s: float,
    ) -> AgentView:
        """Assemble everything this agent knows — and nothing else.

        Note what is read here: ``rt.belief`` for neighbours and leader, ``truth`` only for the
        agent's *own* state (onboard sensing, not a peer link), and pre-briefed mission data.
        ``self._truth`` for other agents is never touched.
        """
        briefing = Briefing(
            slot_index=rt.slot_index,
            formation_shape=self.formation_shape,
            slot_spacing_m=self.mission.behavior.formation.spacing_m,
            cruise_speed_mps=self.mission.flight.cruise_speed_mps,
            cruise_altitude_m=self.mission.flight.cruise_altitude_m,
            waypoints=self._route,
            search_area=self.mission.plan.search_area,
            assigned_lane=rt.lane_offset,
        )
        return AgentView(
            agent_id=rt.agent_id,
            stamp_s=self._now_s,
            dt_s=dt_s,
            self_state=truth,
            briefing=briefing,
            comms=status,
            neighbors=rt.belief.neighbors(self._now_s, fresh_peers),
            leader=rt.belief.leader_belief(self._now_s, fresh=hears_leader),
            goal=self._goal_for(rt),
            own_leader_contact_s=rt.leader_contact_s,
        )

    def _update_progress(self, rt: AgentRuntime, truth: AgentState) -> None:
        """Derive this agent's progress along the briefed path from where it is.

        Deliberately comms-free: the route is loaded before launch, so a jammed agent still
        knows where the mission was going even when it no longer knows where the swarm is.
        Because progress is *derived from position* rather than accumulated, it cannot drift
        out of sync with the rest of the swarm.
        """
        if self.path.length > 0:
            rt.progress_s = self.path.project(truth.position)

    def _goal_for(self, rt: AgentRuntime) -> Vec3 | None:
        """Pure-pursuit lookahead point on the briefed path, plus any assigned search lane."""
        if self.path.length <= 0:
            return None
        target = self.path.point_at(rt.progress_s + self.lookahead_m)
        gx = target.x + rt.lane_offset.x
        gy = target.y + rt.lane_offset.y
        area = self.mission.plan.search_area
        if area is not None:
            # Keep briefed goals inside the briefed box; a lane offset near the edge of a sweep
            # would otherwise send agents outside the area they were told to search.
            gx = max(area[0], min(area[2], gx))
            gy = max(area[1], min(area[3], gy))
        return Vec3(gx, gy, self.mission.flight.cruise_altitude_m)

    # --- observability ------------------------------------------------------------------

    @property
    def now_s(self) -> float:
        return self._now_s

    @property
    def graph(self) -> LinkGraph:
        return self._graph

    def truth(self) -> dict[str, AgentState]:
        return dict(self._truth)

    def state_counts(self) -> dict[str, int]:
        counts = {s.value: 0 for s in CommsState}
        for rt in self.agents.values():
            if rt.last_status:
                counts[rt.last_status.state.value] += 1
        return counts


# --- route helpers ---------------------------------------------------------------------


def _route_for(mission: Mission) -> tuple[Vec3, ...]:
    """The pre-briefed route: explicit waypoints, or a lawnmower sweep of the search area."""
    if mission.plan.waypoints:
        return tuple(
            Vec3(w.x, w.y, mission.flight.cruise_altitude_m) for w in mission.plan.waypoints
        )
    area = mission.plan.search_area
    if area is None:
        return ()
    return _lawnmower(area, mission.flight.cruise_altitude_m)


def _lawnmower(area: tuple[float, float, float, float], alt: float, sweeps: int = 4) -> tuple[Vec3, ...]:
    """Boustrophedon coverage of a rectangle: east, north, west, north, ..."""
    min_x, min_y, max_x, max_y = area
    pts: list[Vec3] = []
    for i in range(sweeps):
        y = min_y + (max_y - min_y) * (i / max(1, sweeps - 1))
        xs = (min_x, max_x) if i % 2 == 0 else (max_x, min_x)
        pts.append(Vec3(xs[0], y, alt))
        pts.append(Vec3(xs[1], y, alt))
    return tuple(pts)


def _lane_offsets(mission: Mission) -> list[Vec3]:
    """Per-agent lateral offsets for area search, assigned offline so they survive jamming.

    The total spread is capped below nominal comms range on purpose. Spacing lanes by a fixed
    per-agent step — the obvious implementation — makes the spread grow with swarm size, so a
    twelve-ship flock ends up wider than its own radio horizon and fragments into disconnected
    clusters before anyone jams it. That is a briefing error masquerading as emergent behaviour,
    and it hides the real comms-denial effect underneath it.

    Lanes only bias coverage; the separation term still sets actual spacing.
    """
    n = mission.swarm.size
    if not mission.plan.is_search or n < 2:
        return [Vec3()] * n
    min_x, min_y, max_x, max_y = mission.plan.search_area  # type: ignore[misc]
    span = min(mission.comms.nominal_range_m * 0.9, (max_y - min_y) * 0.5)
    step = span / (n - 1)
    return [Vec3(0.0, (i - (n - 1) / 2.0) * step, 0.0) for i in range(n)]
