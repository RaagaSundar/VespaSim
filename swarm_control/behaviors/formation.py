"""Formation flying around a virtual leader.

Slot geometry is defined in the leader's body frame (+x along leader heading, +y to its left)
and rotated into the world each tick. Shapes: ``line`` (abreast), ``wedge`` (V), ``grid``.

Degradation behaviour worth understanding before reading the code: an agent needs the leader's
*current* pose to place its slot in the world. The slot index and the shape are pre-briefed and
never lost, but the anchor is a broadcast. So when the leader belief goes stale this behaviour
does not give up — it re-anchors to the nearest still-heard neighbour, reconstructing where the
leader must be from that neighbour's known slot. That is a real technique and it is what makes
the formation *sag* under jamming instead of instantly collapsing.
"""

from __future__ import annotations

import math

from ..contract import Vec3, wrap_angle
from ..view import AgentView, LeaderBelief
from .base import Behavior, altitude_hold


def slot_offset(shape: str, index: int, spacing: float, total: int) -> Vec3:
    """Slot position in the leader's body frame: +x forward, +y left, metres.

    Index 0 is always the reference slot at the leader itself.
    """
    shape = shape.lower()
    if shape == "line":
        # Line abreast: alternate left and right of the leader, no fore/aft stagger.
        rank = (index + 1) // 2
        side = 1 if index % 2 == 1 else -1
        return Vec3(0.0, side * rank * spacing, 0.0)

    if shape == "wedge":
        # V: alternate sides, each rank one step back and one step out.
        rank = (index + 1) // 2
        side = 1 if index % 2 == 1 else -1
        return Vec3(-rank * spacing * math.cos(math.pi / 6), side * rank * spacing * 0.5, 0.0)

    if shape == "grid":
        cols = max(1, int(round(math.sqrt(max(total, 1)))))
        row, col = divmod(index, cols)
        # Centre the grid laterally on the leader so it does not fly lopsided.
        y = (col - (cols - 1) / 2.0) * spacing
        return Vec3(-row * spacing, y, 0.0)

    raise ValueError(f"unknown formation shape {shape!r}; expected line, wedge or grid")


def body_to_world(offset: Vec3, anchor: Vec3, heading_rad: float) -> Vec3:
    """Rotate a body-frame offset by ``heading_rad`` and translate to ``anchor``."""
    c, s = math.cos(heading_rad), math.sin(heading_rad)
    return Vec3(
        anchor.x + offset.x * c - offset.y * s,
        anchor.y + offset.x * s + offset.y * c,
        anchor.z + offset.z,
    )


class FormationBehavior(Behavior):
    name = "formation"

    def __init__(
        self,
        *,
        swarm_size: int,
        position_gain: float = 0.9,
        max_speed_mps: float = 14.0,
        reanchor_enabled: bool = True,
    ) -> None:
        self.swarm_size = swarm_size
        self.position_gain = position_gain
        self.max_speed_mps = max_speed_mps
        self.reanchor_enabled = reanchor_enabled

    def desired_velocity(self, view: AgentView) -> Vec3:
        anchor = self._anchor(view)
        if anchor is None:
            # No leader belief and nothing to re-anchor against. The behaviour has no opinion;
            # degradation.py decides what happens instead of guessing here.
            return Vec3()

        target = body_to_world(
            slot_offset(
                view.briefing.formation_shape,
                view.briefing.slot_index,
                view.briefing.slot_spacing_m,
                self.swarm_size,
            ),
            anchor.position,
            anchor.heading_rad,
        )

        # Track the slot, and carry the anchor's velocity as feed-forward so the formation
        # does not permanently trail the leader by a proportional-control error.
        #
        # Only the *correction* is scaled by confidence, never the feed-forward. Cruise speed
        # along the briefed track is briefed knowledge and stays trustworthy no matter how bad
        # comms get; it is the slot correction that depends on believing the anchor. Throttling
        # both — the obvious version — makes jammed agents fall progressively behind until they
        # are out of range even after leaving the zone, so the swarm can never re-form.
        err = Vec3(target.x - view.position.x, target.y - view.position.y, 0.0)
        cmd = anchor.velocity.with_z(0.0) + err * self.position_gain * anchor.confidence
        return cmd.clamped(self.max_speed_mps).with_z(altitude_hold(view))

    def _anchor(self, view: AgentView) -> LeaderBelief | None:
        """The reference this agent will hang its slot from."""
        leader = view.leader
        if leader is not None and leader.fresh:
            return leader

        if self.reanchor_enabled:
            # Leader stale. A neighbour we can still hear knows its own slot, so we can back out
            # where the leader must be from that neighbour's position. Prefer the freshest.
            rebuilt = self._reanchor_from_neighbors(view)
            if rebuilt is not None:
                # Only prefer the rebuild if it beats the stale leader belief we already have.
                if leader is None or rebuilt.confidence > leader.confidence:
                    return rebuilt

        # Fall back to the dead-reckoned leader if we still have any confidence in it.
        if leader is not None and leader.confidence > 0.0:
            return leader

        # Last resort: synthesise an anchor from the pre-briefed track.
        return self._route_anchor(view)

    def _route_anchor(self, view: AgentView) -> LeaderBelief | None:
        """Continue on the briefed track with no anchor at all.

        When the *leader itself* flies into a jammer its beacon range collapses too, so the
        entire formation loses the anchor on the same tick. Nobody is better informed, so
        re-anchoring cannot help — and the naive response, parking until someone comes back,
        leaves the swarm hovering inside contested airspace, which is close to the worst
        possible action. The briefed answer is to continue on the briefed track.

        The anchor is placed so that *this agent's own slot* lands on where it already is. The
        correction term therefore goes to zero and the agent simply flies the leg at cruise,
        holding whatever geometry it had at the moment of loss. Crucially each agent does this
        from its own position, with no shared datum — so the formation holds briefly and then
        visibly decays as their dynamics diverge, which is an honest depiction of what losing
        the reference costs rather than a scripted animation of it.
        """
        if view.goal is None:
            return None
        to_goal = Vec3(view.goal.x - view.position.x, view.goal.y - view.position.y, 0.0)
        if to_goal.norm_xy() < 1e-3:
            return None
        heading = to_goal.heading()
        offset = slot_offset(
            view.briefing.formation_shape,
            view.briefing.slot_index,
            view.briefing.slot_spacing_m,
            self.swarm_size,
        )
        c, s = math.cos(heading), math.sin(heading)
        anchor_pos = Vec3(
            view.position.x - (offset.x * c - offset.y * s),
            view.position.y - (offset.x * s + offset.y * c),
            view.position.z - offset.z,
        )
        return LeaderBelief(
            position=anchor_pos,
            velocity=to_goal.normalized() * view.briefing.cruise_speed_mps,
            heading_rad=heading,
            age_s=float("inf"),
            fresh=False,
            # Near-zero: the geometry is a guess, so almost no correction authority. The
            # feed-forward still flies the leg at briefed cruise.
            confidence=0.05,
        )

    def _reanchor_from_neighbors(self, view: AgentView) -> LeaderBelief | None:
        """Rebuild the leader anchor from a *better-informed* neighbour.

        The provenance check is what stops this from being a disaster. Two agents that have both
        lost the leader can each reconstruct it from the other, agree exactly, and fly a shared
        phantom — a perfectly stable consensus with nothing real underneath. Requiring the
        source to have heard the leader more recently than we did forces information to flow
        strictly outward from agents in genuine contact, so no cycle can form.
        """
        best = None
        for nbr in view.neighbors:
            if not nbr.fresh:
                continue
            if nbr.leader_contact_s <= view.own_leader_contact_s:
                continue  # not better informed than us — following it would close a loop
            slot = _slot_index_of(nbr.agent_id)
            if slot is None:
                continue
            offset = slot_offset(
                view.briefing.formation_shape,
                slot,
                view.briefing.slot_spacing_m,
                self.swarm_size,
            )
            # Invert body_to_world: leader_pos = nbr_pos - R(heading) @ offset.
            c, s = math.cos(nbr.heading_rad), math.sin(nbr.heading_rad)
            leader_pos = Vec3(
                nbr.position.x - (offset.x * c - offset.y * s),
                nbr.position.y - (offset.x * s + offset.y * c),
                nbr.position.z - offset.z,
            )
            # Reconstruction is second-hand, so cap its confidence below a direct leader link
            # and decay it by how stale the *source's* leader contact is — a neighbour relaying
            # four-second-old knowledge is not worth as much as one that just heard the leader.
            leader_age = max(0.0, view.stamp_s - nbr.leader_contact_s)
            relay_conf = 1.0 / (1.0 + leader_age)
            cand = LeaderBelief(
                position=leader_pos,
                velocity=nbr.velocity,
                heading_rad=nbr.heading_rad,
                age_s=nbr.age_s,
                fresh=False,
                confidence=min(0.8, nbr.confidence_social * relay_conf),
            )
            if best is None or cand.confidence > best.confidence:
                best = cand
        return best


def _slot_index_of(agent_id: str) -> int | None:
    """Recover a slot index from a conventional ``uav_03`` id.

    Slot assignment is pre-briefed and identical across the swarm, so an agent can infer a
    neighbour's slot without asking it — which matters, because asking requires the radio.
    """
    tail = agent_id.rsplit("_", 1)[-1]
    return int(tail) if tail.isdigit() else None
