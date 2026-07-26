"""The degradation ladder: rung ordering, hysteresis, and the fallback actions."""

from __future__ import annotations

import math

import pytest

from swarm_control.contract import AgentState, CommandType, Vec3
from swarm_control.degradation import DegradationController
from swarm_control.mission import CommsSpec, FlightSpec
from swarm_control.view import AgentView, Briefing, CommsState, CommsStatus

COMMS = CommsSpec(
    degraded_after_s=0.4, lost_link_after_s=1.2, safe_hover_after_s=6.0,
    recover_hold_s=1.5, heading_hold_decay_s=8.0,
)
FLIGHT = FlightSpec(cruise_speed_mps=10.0, cruise_altitude_m=30.0, max_speed_mps=15.0)


def make_controller() -> DegradationController:
    return DegradationController("uav_00", COMMS, FLIGHT)


def make_view(pos=Vec3(0, 0, 30), vel=Vec3(10, 0, 0), heading=0.0) -> AgentView:
    state = AgentState(agent_id="uav_00", stamp_ns=0, position=pos, velocity=vel,
                       heading_rad=heading)
    briefing = Briefing(slot_index=0, formation_shape="wedge", slot_spacing_m=14.0,
                        cruise_speed_mps=10.0, cruise_altitude_m=30.0)
    status = CommsStatus(state=CommsState.NOMINAL, effective_range_m=100.0, in_denied_zone=False,
                         denied_zone_id=None, fresh_link_count=0, believed_neighbor_count=0,
                         time_since_any_contact_s=0.0)
    return AgentView(agent_id="uav_00", stamp_s=0.0, dt_s=0.05, self_state=state,
                     briefing=briefing, comms=status)


def run(ctrl, *, t, primary, secondary=False, briefed=False):
    return ctrl.update(
        now_s=t, has_primary_reference=primary, has_secondary_reference=secondary,
        has_briefed_fallback=briefed, fresh_link_count=1 if primary else 0,
        believed_count=0, in_denied_zone=False, zone_id=None, effective_range_m=100.0,
    )


def test_ladder_descends_in_order_when_blind():
    c = make_controller()
    run(c, t=0.0, primary=True)
    assert run(c, t=0.3, primary=False).state is CommsState.NOMINAL
    assert run(c, t=0.5, primary=False).state is CommsState.DEGRADED
    assert run(c, t=2.0, primary=False).state is CommsState.LOST_LINK
    assert run(c, t=7.0, primary=False).state is CommsState.SAFE_HOVER


def test_secondary_reference_pins_at_degraded_and_never_escalates():
    """A neighbour-relayed anchor is real information: it must stop the blind timer.

    Without this, an agent that can still hear a better-informed wingman would march down the
    ladder to SAFE_HOVER while actively coordinating, which is both wrong and invisible.
    """
    c = make_controller()
    run(c, t=0.0, primary=True)
    for t in (1.0, 3.0, 10.0, 60.0):
        assert run(c, t=t, primary=False, secondary=True).state is CommsState.DEGRADED


def test_recovery_is_hysteretic():
    """Regaining contact must not snap straight back to NOMINAL."""
    c = make_controller()
    run(c, t=0.0, primary=True)
    run(c, t=3.0, primary=False)
    assert c.state is CommsState.LOST_LINK

    assert run(c, t=3.1, primary=True).state is CommsState.DEGRADED
    assert run(c, t=4.0, primary=True).state is CommsState.DEGRADED   # inside hold window
    assert run(c, t=4.7, primary=True).state is CommsState.NOMINAL    # 1.5 s elapsed


def test_boundary_flicker_does_not_reach_nominal():
    """An agent loitering on a zone edge must not chatter between rungs."""
    c = make_controller()
    run(c, t=0.0, primary=True)
    run(c, t=2.0, primary=False)
    t = 2.0
    for _ in range(20):        # alternate contact every 0.2 s for 4 s
        t += 0.2
        run(c, t=t, primary=True)
        t += 0.2
        run(c, t=t, primary=False)
    assert c.state is not CommsState.NOMINAL


def test_briefed_fallback_suppresses_safe_hover():
    """An agent executing a briefed route is not flying blind and must not park."""
    c = make_controller()
    run(c, t=0.0, primary=True)
    assert run(c, t=30.0, primary=False, briefed=True).state is CommsState.LOST_LINK
    assert run(c, t=30.0, primary=False, briefed=False).state is CommsState.SAFE_HOVER


def test_lost_link_holds_last_known_heading():
    c = make_controller()
    view = make_view()
    run(c, t=0.0, primary=True)
    c.apply(view, Vec3(0, 10, 0), 0.0)          # travelling due north; heading recorded
    run(c, t=3.0, primary=False)
    out = c.apply(view, Vec3(0, 0, 0), 3.0)     # behaviour has no opinion
    assert c.frozen_heading_rad == pytest.approx(math.pi / 2, abs=1e-6)
    assert out.y > 0 and abs(out.x) < 1e-6


def test_held_heading_decays_rather_than_flying_away_forever():
    c = make_controller()
    view = make_view()
    run(c, t=0.0, primary=True)
    c.apply(view, Vec3(10, 0, 0), 0.0)
    run(c, t=2.0, primary=False)
    early = c.apply(view, Vec3(), 2.0).norm_xy()
    late = c.apply(view, Vec3(), 20.0).norm_xy()
    assert late < early


def test_lost_link_prefers_briefed_intent_over_frozen_heading():
    """Holding last heading throws away good information when a route is still being flown."""
    c = make_controller()
    view = make_view()
    run(c, t=0.0, primary=True)
    c.apply(view, Vec3(10, 0, 0), 0.0)
    run(c, t=3.0, primary=False, briefed=True)
    out = c.apply(view, Vec3(0, 8, 0), 3.0)     # route fallback wants to fly north
    assert out.y > 0 and c.frozen_heading_rad is None


def test_degraded_caps_speed_at_cruise():
    c = make_controller()
    view = make_view()
    run(c, t=0.0, primary=True)
    run(c, t=0.6, primary=False)
    assert c.state is CommsState.DEGRADED
    out = c.apply(view, Vec3(15, 0, 0), 0.6)
    assert out.norm_xy() == pytest.approx(FLIGHT.cruise_speed_mps, abs=1e-6)


def test_safe_hover_emits_contract_hold_command():
    """HOLD is defined to be honoured with no further commands — exactly a blind agent's case."""
    c = make_controller()
    view = make_view()
    run(c, t=0.0, primary=True)
    run(c, t=30.0, primary=False)
    assert c.state is CommsState.SAFE_HOVER
    cmd = c.command(view, Vec3(), 0)
    assert cmd.type is CommandType.HOLD
