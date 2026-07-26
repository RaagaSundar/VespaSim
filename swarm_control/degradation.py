"""The comms-denial fallback ladder.

Behaviours say what the agent *wants* to do given what it believes. This module decides what it
actually does when those beliefs stop arriving. Keeping the two apart is deliberate: folding
"what to do when jammed" into the formation maths produces a function nobody can read and a
failure mode nobody can test.

The ladder, and why each rung exists:

``NOMINAL``     Fresh reference. Behaviour output passes through untouched.

``DEGRADED``    The reference is stale and being dead-reckoned, or was only reconstructed
                second-hand from a neighbour. The behaviour has already softened itself — the
                formation controller scales its authority by anchor confidence, flocking weights
                every term by belief confidence — so this rung mostly adds conservatism: speed
                is capped at cruise rather than max, because flying fast on a guess is how you
                lose an airframe. The visible sag comes from the information loss, not from an
                artificial "if degraded, slow down" rule.

``LOST_LINK``   No usable reference at all. The agent holds its **last known heading**: the
                heading is frozen at the instant of loss and flown at the last good speed,
                decaying over ``heading_hold_decay_s``. Altitude hold continues because cruise
                altitude is pre-briefed and needs no radio. Freezing *heading* rather than
                replaying the last velocity vector matters — the last velocity is often a
                transient correction toward a slot, and replaying it flies the agent sideways.

``SAFE_HOVER``  Dead-reckoned past the point of usefulness. Emit a HOLD command and stop.
                This is flyaway prevention: an agent that has been blind for six seconds does
                not know where anyone is, and continuing to fly is how a jammed swarm turns
                into scattered wreckage.

Recovery is **hysteretic**. Regaining contact does not restore ``NOMINAL`` immediately; the agent
must hold continuous contact for ``recover_hold_s`` first, climbing back through ``DEGRADED``.
Without this an agent loitering on a zone boundary flickers between rungs several times a
second, which produces visible twitching and, worse, repeatedly re-freezes the held heading.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .contract import AgentCommand, Vec3, wrap_angle
from .mission import CommsSpec, FlightSpec
from .view import AgentView, CommsState, CommsStatus


@dataclass(slots=True)
class _Frozen:
    """The last state we trusted, captured while we still had a reference."""

    heading_rad: float
    speed_mps: float
    frozen_at_s: float


class DegradationController:
    """One per agent. Owns the ladder state and the fallback actions."""

    def __init__(self, agent_id: str, comms: CommsSpec, flight: FlightSpec) -> None:
        self.agent_id = agent_id
        self.comms = comms
        self.flight = flight
        self.state = CommsState.NOMINAL
        self._last_contact_s: float | None = None
        self._contact_since_s: float | None = None
        self._frozen: _Frozen | None = None
        self._last_good_heading = 0.0
        self._last_good_speed = 0.0

    # --- ladder -----------------------------------------------------------------------

    def update(
        self,
        *,
        now_s: float,
        has_primary_reference: bool,
        has_secondary_reference: bool = False,
        has_briefed_fallback: bool = False,
        fresh_link_count: int,
        believed_count: int,
        in_denied_zone: bool,
        zone_id: str | None,
        effective_range_m: float,
    ) -> CommsStatus:
        """Advance the state machine one tick and report the resulting status.

        The two-tier reference is the important part. For formation flying the *primary*
        reference is the leader broadcast; a neighbour is only a *secondary* reference, good
        enough to reconstruct the anchor second-hand but not good enough to call nominal.
        Collapsing them into one boolean makes an agent that has lost the leader but can still
        hear a wingman report full health while it quietly stops making progress — which is
        exactly the bug this signature exists to prevent.

        A secondary reference stops the blind timer but pins the agent at DEGRADED: it still
        has information, so it must not escalate to LOST_LINK, but that information is
        second-hand, so it is not NOMINAL either.
        """
        has_any = has_primary_reference or has_secondary_reference
        if has_any:
            self._last_contact_s = now_s
        if has_primary_reference:
            if self._contact_since_s is None:
                self._contact_since_s = now_s
        else:
            self._contact_since_s = None

        blind_for = self._blind_duration(now_s, has_any)
        self.state = self._resolve_state(
            now_s, has_primary_reference, has_secondary_reference, has_briefed_fallback, blind_for
        )

        return CommsStatus(
            state=self.state,
            effective_range_m=effective_range_m,
            in_denied_zone=in_denied_zone,
            denied_zone_id=zone_id,
            fresh_link_count=fresh_link_count,
            believed_neighbor_count=believed_count,
            time_since_any_contact_s=blind_for,
            reason=self._reason(
                has_primary_reference, has_secondary_reference, blind_for, in_denied_zone, zone_id
            ),
        )

    def _blind_duration(self, now_s: float, has_any_reference: bool) -> float:
        if has_any_reference:
            return 0.0
        if self._last_contact_s is None:
            # Never had contact. Treat startup as blind from t=0 rather than infinitely blind,
            # so agents do not spawn straight into SAFE_HOVER before the first tick lands.
            return now_s
        return max(0.0, now_s - self._last_contact_s)

    def _resolve_state(
        self,
        now_s: float,
        has_primary: bool,
        has_secondary: bool,
        has_briefed_fallback: bool,
        blind_for: float,
    ) -> CommsState:
        if has_primary:
            if self.state is CommsState.NOMINAL:
                return CommsState.NOMINAL
            held = now_s - (self._contact_since_s if self._contact_since_s is not None else now_s)
            if held >= self.comms.recover_hold_s:
                return CommsState.NOMINAL
            # Contact is back but unproven. Sit in DEGRADED for the hysteresis window rather
            # than snapping to NOMINAL and re-collapsing on the next boundary flicker.
            return CommsState.DEGRADED

        if has_secondary:
            # Coordinating on second-hand information. Real capability, honestly degraded.
            return CommsState.DEGRADED

        if blind_for >= self.comms.safe_hover_after_s and not has_briefed_fallback:
            # Safe hover is flyaway prevention for an agent with *nothing* to fly: no anchor,
            # no peers, no briefed track. An agent that still has a briefed track is not flying
            # blind, it is executing a plan, and stopping it in contested airspace would be
            # worse than letting it continue. So the briefed track suppresses this rung.
            return CommsState.SAFE_HOVER
        if blind_for >= self.comms.lost_link_after_s:
            return CommsState.LOST_LINK
        if blind_for >= self.comms.degraded_after_s:
            return CommsState.DEGRADED

        # Blind, but only briefly. Hold the current rung rather than reporting NOMINAL: a short
        # gap is not evidence of recovery, and promoting on one would let an agent flickering on
        # a zone boundary bounce DEGRADED -> NOMINAL every time the link drops for under
        # `degraded_after_s`, defeating the recovery hysteresis entirely.
        return self.state

    def _reason(
        self,
        has_primary: bool,
        has_secondary: bool,
        blind_for: float,
        in_zone: bool,
        zone_id: str | None,
    ) -> str:
        # Action first, cause second: the roster column is narrow and the *action* is what a
        # viewer needs to read at a glance.
        if self.state is CommsState.NOMINAL:
            return "links nominal"
        where = f" · {zone_id}" if in_zone and zone_id else ""
        if has_primary:
            return f"reacquired — rejoin hold{where}"
        if has_secondary:
            return f"re-anchored on neighbour — leader lost{where}"
        if self.state is CommsState.SAFE_HOVER:
            return f"safe hover — blind {blind_for:.0f}s{where}"
        if self.state is CommsState.LOST_LINK:
            return f"holding last heading — blind {blind_for:.0f}s{where}"
        return f"dead reckoning — stale {blind_for:.1f}s{where}"

    # --- action -----------------------------------------------------------------------

    def apply(self, view: AgentView, desired: Vec3, now_s: float) -> Vec3:
        """Wrap the behaviour's desired velocity with whatever this rung requires."""
        if self.state in (CommsState.NOMINAL, CommsState.DEGRADED):
            # Record a trustworthy heading while we still have one, so the frozen fallback has
            # something sane to freeze. Only from meaningful motion — a near-stationary agent's
            # heading is numerical noise.
            speed = desired.norm_xy()
            if speed > 0.5:
                self._last_good_heading = desired.heading()
                self._last_good_speed = speed
            self._frozen = None

            if self.state is CommsState.DEGRADED:
                return _cap_horizontal(desired, self.flight.cruise_speed_mps)
            return desired

        if self.state is CommsState.LOST_LINK:
            # If the behaviour still produced a meaningful intent, it is flying the pre-briefed
            # track (see FormationBehavior._route_anchor) and should be allowed to continue,
            # capped at cruise. Holding last heading is strictly worse when a briefed route
            # exists — it throws away good information.
            if desired.norm_xy() > 0.5:
                self._frozen = None
                return _cap_horizontal(desired, self.flight.cruise_speed_mps)
            # Nothing briefed and nobody audible: hold the last heading we trusted.
            return self._hold_last_heading(view, now_s)

        return Vec3(0.0, 0.0, _vertical(desired))

    def _hold_last_heading(self, view: AgentView, now_s: float) -> Vec3:
        """Fly the frozen heading, decaying, with altitude hold still active."""
        if self._frozen is None:
            heading = self._last_good_heading
            speed = self._last_good_speed
            if speed <= 0.5:
                # Never established a good heading — fall back to current motion, then to
                # attitude. Better than freezing a meaningless zero.
                actual = view.velocity.with_z(0.0)
                heading = actual.heading() if actual.norm_xy() > 0.5 else view.self_state.heading_rad
                speed = max(actual.norm_xy(), 0.0)
            self._frozen = _Frozen(
                heading_rad=wrap_angle(heading),
                speed_mps=min(speed, self.flight.cruise_speed_mps),
                frozen_at_s=now_s,
            )

        held_for = max(0.0, now_s - self._frozen.frozen_at_s)
        tau = max(1e-3, self.comms.heading_hold_decay_s)
        # Decay so an agent that never regains contact bleeds off speed instead of departing
        # the area at cruise. SAFE_HOVER will catch it, but this makes the approach gradual.
        speed = self._frozen.speed_mps * math.exp(-held_for / tau)
        return Vec3(
            speed * math.cos(self._frozen.heading_rad),
            speed * math.sin(self._frozen.heading_rad),
            _vertical_hold(view),
        )

    def command(self, view: AgentView, velocity: Vec3, stamp_ns: int) -> AgentCommand:
        """Build the contract command for this rung.

        ``SAFE_HOVER`` uses the contract's ``HOLD`` type rather than a zero velocity, because
        HOLD is defined to be honoured even if no further commands arrive (contract §4.2) —
        which is exactly the situation a blind agent is in.
        """
        if self.state is CommsState.SAFE_HOVER:
            return AgentCommand.hold(view.agent_id, stamp_ns, yaw_rad=view.self_state.heading_rad)
        if self.state is CommsState.LOST_LINK and self._frozen is not None:
            return AgentCommand.velocity_cmd(
                view.agent_id, stamp_ns, velocity, yaw_rad=self._frozen.heading_rad
            )
        return AgentCommand.velocity_cmd(view.agent_id, stamp_ns, velocity)

    @property
    def frozen_heading_rad(self) -> float | None:
        return self._frozen.heading_rad if self._frozen else None


def _cap_horizontal(v: Vec3, limit: float) -> Vec3:
    horizontal = v.with_z(0.0).clamped(limit)
    return horizontal.with_z(v.z)


def _vertical(v: Vec3) -> float:
    return v.z


def _vertical_hold(view: AgentView, gain: float = 0.8, limit: float = 3.0) -> float:
    err = view.briefing.cruise_altitude_m - view.position.z
    return max(-limit, min(limit, err * gain))
