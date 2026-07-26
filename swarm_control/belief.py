"""Per-agent belief about the rest of the swarm.

One ``BeliefStore`` per agent. It is refreshed only for peers the link graph says are currently
reachable, so an agent's picture of the world drifts away from truth exactly as fast as its radio
situation deserves. This is the object that makes comms denial mean something: behaviours read
beliefs, never truth, and a jammed agent's beliefs simply stop updating.

Design notes on the parts that are easy to get wrong:

**Dead reckoning decays.** A ghost is extrapolated forward from its last heard velocity, but the
extrapolated velocity is damped toward zero as the belief ages. Straight-line extrapolation held
at full confidence sends ghosts flying off the map, which then shoves live agents around via the
separation term — the jamming would produce motion *artefacts* rather than degradation.

**Uncertainty grows even though position is a point estimate.** Consumers get an
``uncertainty_m`` radius alongside the estimate so they can widen stand-off rather than pretend
the estimate is exact.

**Two confidences, not one.** ``confidence_separation`` decays over a longer TTL than
``confidence_social``. See ``behaviors/flocking.py`` for why.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .contract import AgentState, Vec3
from .mission import CommsSpec
from .view import LeaderBelief, NeighborObservation

VELOCITY_DECAY_TAU_S = 2.0
"""Time constant for damping a ghost's extrapolated velocity toward zero."""

UNCERTAINTY_BASE_MPS = 1.5
UNCERTAINTY_SPEED_FRACTION = 0.4
"""Uncertainty grows at ``BASE + FRACTION * speed`` metres per second of staleness — a slow
neighbour is more predictable than a fast one."""


@dataclass(slots=True)
class _Record:
    position: Vec3
    velocity: Vec3
    heading_rad: float
    heard_at_s: float
    leader_contact_s: float = float("-inf")
    """The peer's own last direct leader contact, piggybacked on the same radio link.

    This is swarm-layer telemetry, not vehicle state — it rides on the swarm's own internal
    channel, which the contract explicitly leaves private to this track (§3). It is available
    exactly when the peer is audible, which is the point: provenance degrades with the link
    that carries it.
    """


@dataclass(slots=True)
class _LeaderRecord:
    position: Vec3
    velocity: Vec3
    heading_rad: float
    heard_at_s: float


class BeliefStore:
    """What one agent believes about its peers and the virtual leader."""

    def __init__(self, agent_id: str, spec: CommsSpec) -> None:
        self.agent_id = agent_id
        self.spec = spec
        self._peers: dict[str, _Record] = {}
        self._leader: _LeaderRecord | None = None
        self._last_any_contact_s: float | None = None

    # --- intake -----------------------------------------------------------------------

    def observe_peer(
        self, state: AgentState, now_s: float, peer_leader_contact_s: float = float("-inf")
    ) -> None:
        """Called only when the link graph says this peer is reachable this tick."""
        if not state.valid:
            # Contract §4.1: an invalid pose is a dropped message, not data. Feeding it in
            # would poison the belief and the dead reckoning built on top of it.
            return
        self._peers[state.agent_id] = _Record(
            position=state.position,
            velocity=state.velocity,
            heading_rad=state.heading_rad,
            heard_at_s=now_s,
            leader_contact_s=peer_leader_contact_s,
        )
        self._last_any_contact_s = now_s

    def observe_leader(
        self, position: Vec3, velocity: Vec3, heading_rad: float, now_s: float
    ) -> None:
        self._leader = _LeaderRecord(position, velocity, heading_rad, now_s)
        self._last_any_contact_s = now_s

    # --- readout ----------------------------------------------------------------------

    def neighbors(self, now_s: float, fresh_ids: set[str]) -> tuple[NeighborObservation, ...]:
        """Believed neighbours, dead-reckoned as needed. Expired entries are dropped."""
        out: list[NeighborObservation] = []
        expired: list[str] = []
        for peer_id, rec in self._peers.items():
            age = max(0.0, now_s - rec.heard_at_s)
            if age > self.spec.belief_ttl_separation_s:
                # Held to the longer of the two TTLs; past that the estimate is worthless.
                expired.append(peer_id)
                continue
            est_pos, est_vel = _dead_reckon(rec.position, rec.velocity, age)
            out.append(
                NeighborObservation(
                    agent_id=peer_id,
                    position=est_pos,
                    velocity=est_vel,
                    heading_rad=rec.heading_rad,
                    age_s=age,
                    fresh=peer_id in fresh_ids,
                    confidence_separation=_confidence(age, self.spec.belief_ttl_separation_s),
                    confidence_social=_confidence(age, self.spec.belief_ttl_social_s),
                    uncertainty_m=_uncertainty(rec.velocity, age),
                    leader_contact_s=rec.leader_contact_s,
                )
            )
        for peer_id in expired:
            del self._peers[peer_id]
        return tuple(out)

    def leader_belief(self, now_s: float, fresh: bool) -> LeaderBelief | None:
        rec = self._leader
        if rec is None:
            return None
        age = max(0.0, now_s - rec.heard_at_s)
        if age > self.spec.belief_ttl_separation_s:
            self._leader = None
            return None
        est_pos, est_vel = _dead_reckon(rec.position, rec.velocity, age)
        return LeaderBelief(
            position=est_pos,
            velocity=est_vel,
            heading_rad=rec.heading_rad,
            age_s=age,
            fresh=fresh,
            confidence=_confidence(age, self.spec.belief_ttl_social_s),
        )

    def time_since_any_contact_s(self, now_s: float) -> float:
        if self._last_any_contact_s is None:
            return math.inf
        return max(0.0, now_s - self._last_any_contact_s)

    @property
    def believed_count(self) -> int:
        return len(self._peers)


# --- helpers ------------------------------------------------------------------------------


def _dead_reckon(position: Vec3, velocity: Vec3, age_s: float) -> tuple[Vec3, Vec3]:
    """Extrapolate forward with an exponentially damped velocity.

    Integrating ``v0 * exp(-t/tau)`` gives a finite displacement of ``v0 * tau`` as t grows,
    so a ghost coasts to a stop instead of flying off the map.
    """
    if age_s <= 0.0:
        return position, velocity
    tau = VELOCITY_DECAY_TAU_S
    decay = math.exp(-age_s / tau)
    displacement = velocity * (tau * (1.0 - decay))
    return position + displacement, velocity * decay


def _confidence(age_s: float, ttl_s: float) -> float:
    if ttl_s <= 0.0:
        return 0.0
    return max(0.0, min(1.0, 1.0 - age_s / ttl_s))


def _uncertainty(velocity: Vec3, age_s: float) -> float:
    return age_s * (UNCERTAINTY_BASE_MPS + UNCERTAINTY_SPEED_FRACTION * velocity.norm())
