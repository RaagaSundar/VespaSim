"""What a single agent knows.

This module encodes the central design decision of the whole swarm layer: **behaviours never see
global truth.** A coordination controller that computes every agent's command from a complete
world snapshot makes comms denial cosmetic — you can jam whatever you like and the maths does not
change. So the controller builds one ``AgentView`` per agent per tick, containing only what that
agent could actually have received given the current link graph, and behaviours accept nothing
else.

The other half of that decision is drawing the line between what needs a radio and what does not:

- **Pre-briefed** (survives total comms loss): the route, the search area, the formation shape,
  the agent's own slot index, cruise speed and altitude. All of it is loaded before launch.
- **Onboard** (survives total comms loss): the agent's own state. GPS/IMU are not peer links.
- **Requires comms** (degrades): neighbour states, and the virtual leader's *current* pose.

That split is what makes the degradation interesting rather than binary. A jammed agent still
knows where the mission was going; it just no longer knows where the formation *is*.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

from .contract import AgentState, Vec3


class CommsState(str, Enum):
    """Rungs of the degradation ladder. See ``degradation.py`` for the transition rules."""

    NOMINAL = "NOMINAL"
    """Fresh links to the references this behaviour needs. Full performance."""

    DEGRADED = "DEGRADED"
    """Some references stale and being dead-reckoned. Still coordinating, less well."""

    LOST_LINK = "LOST_LINK"
    """No usable references. Holding last known heading."""

    SAFE_HOVER = "SAFE_HOVER"
    """Dead-reckoned too long to be trusted. Decelerating to a stop rather than flying away."""


@dataclass(frozen=True, slots=True)
class NeighborObservation:
    """One neighbour as *believed* by this agent — not as it truly is.

    When the link is up this mirrors the received state. When the link is down, ``position`` is
    dead-reckoned forward from the last heard state and the confidences decay.
    """

    agent_id: str
    position: Vec3
    velocity: Vec3
    heading_rad: float
    age_s: float
    """Seconds since this neighbour was last actually heard. 0.0 means heard this tick."""

    fresh: bool
    """True iff the link is up right now."""

    confidence_separation: float
    """Decays slowly. Collision avoidance should keep trusting a stale ghost."""

    confidence_social: float
    """Decays quickly. Cohesion and alignment should stop trusting a stale ghost early."""

    uncertainty_m: float = 0.0
    """Radius of where this neighbour might actually be, growing with ``age_s``.

    Separation widens its stand-off by this much, so the longer an agent has been jammed the
    wider a berth it gives its ghosts. Dropping the neighbour outright would be worse; flying
    through it as though the stale position were exact would be worse still.
    """

    leader_contact_s: float = float("-inf")
    """Sim time at which this neighbour last heard the leader *directly*, as of when we last
    heard the neighbour.

    This is provenance, and it exists to break a cycle. Without it, two agents that have both
    lost the leader will happily reconstruct its position from each other, agree perfectly, and
    fly the resulting phantom into the ground — a stable consensus with no ground truth behind
    it. Re-anchoring is only permitted from a neighbour strictly better informed than you are,
    which forces information to flow outward from agents in real leader contact and makes loops
    impossible.
    """

    @property
    def is_ghost(self) -> bool:
        return not self.fresh


@dataclass(frozen=True, slots=True)
class LeaderBelief:
    """The virtual leader as believed by this agent.

    The leader is a broadcast reference, modelled as a node in the comms graph. An agent deep
    inside a jammer loses it and can no longer place its formation slot in the world.
    """

    position: Vec3
    velocity: Vec3
    heading_rad: float
    age_s: float
    fresh: bool
    confidence: float


@dataclass(frozen=True, slots=True)
class Briefing:
    """Pre-briefed mission data. Loaded before launch, so it survives total comms loss."""

    slot_index: int
    formation_shape: str
    slot_spacing_m: float
    cruise_speed_mps: float
    cruise_altitude_m: float
    waypoints: tuple[Vec3, ...] = ()
    search_area: tuple[float, float, float, float] | None = None
    """(min_x, min_y, max_x, max_y) if the mission is an area search rather than a route."""

    assigned_lane: Vec3 | None = None
    """Per-agent search offset, assigned offline so goal-seeking survives jamming."""


@dataclass(frozen=True, slots=True)
class CommsStatus:
    """This agent's own picture of its radio situation."""

    state: CommsState
    effective_range_m: float
    in_denied_zone: bool
    denied_zone_id: str | None
    fresh_link_count: int
    believed_neighbor_count: int
    time_since_any_contact_s: float
    reason: str = ""
    """Human-readable why-this-rung, surfaced on the dashboard."""


@dataclass(frozen=True, slots=True)
class AgentView:
    """The complete input to a behaviour. If it is not in here, the agent does not know it."""

    agent_id: str
    stamp_s: float
    dt_s: float
    self_state: AgentState
    briefing: Briefing
    comms: CommsStatus
    neighbors: tuple[NeighborObservation, ...] = ()
    leader: LeaderBelief | None = None
    goal: Vec3 | None = None
    """Current mission goal. Pre-briefed, so it survives jamming — but under formation the
    agent still needs the leader to know *where in the formation* it belongs."""

    own_leader_contact_s: float = float("-inf")
    """When this agent last heard the leader directly. Compared against neighbours'
    ``leader_contact_s`` to decide who is better informed. See ``NeighborObservation``."""

    @property
    def position(self) -> Vec3:
        return self.self_state.position

    @property
    def velocity(self) -> Vec3:
        return self.self_state.velocity

    def fresh_neighbors(self) -> tuple[NeighborObservation, ...]:
        return tuple(n for n in self.neighbors if n.fresh)
