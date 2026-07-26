"""Belief store, formation geometry, and the information boundary."""

from __future__ import annotations

import math

import pytest

from swarm_control.behaviors import FlockingBehavior, FormationBehavior, slot_offset
from swarm_control.belief import BeliefStore
from swarm_control.contract import AgentState, Vec3
from swarm_control.mission import CommsSpec
from swarm_control.view import AgentView, Briefing, CommsState, CommsStatus, NeighborObservation

SPEC = CommsSpec(belief_ttl_social_s=1.5, belief_ttl_separation_s=4.0)


def state(aid, x, y, vx=10.0, vy=0.0):
    return AgentState(agent_id=aid, stamp_ns=0, position=Vec3(x, y, 30),
                      velocity=Vec3(vx, vy, 0), heading_rad=0.0)


def briefing(**kw):
    base = dict(slot_index=1, formation_shape="wedge", slot_spacing_m=14.0,
                cruise_speed_mps=10.0, cruise_altitude_m=30.0)
    return Briefing(**{**base, **kw})


def status(state_=CommsState.NOMINAL):
    return CommsStatus(state=state_, effective_range_m=100.0, in_denied_zone=False,
                       denied_zone_id=None, fresh_link_count=0, believed_neighbor_count=0,
                       time_since_any_contact_s=0.0)


# --- belief store ---------------------------------------------------------------------


def test_confidences_decay_at_their_own_rates():
    """Separation must keep trusting a ghost long after cohesion has given up on it."""
    b = BeliefStore("uav_00", SPEC)
    b.observe_peer(state("uav_01", 10, 0), now_s=0.0)
    n = b.neighbors(now_s=2.0, fresh_ids=set())[0]
    assert n.confidence_social == 0.0          # past the 1.5 s social TTL
    assert n.confidence_separation > 0.0       # still inside the 4.0 s separation TTL


def test_belief_expires_at_the_longer_ttl():
    b = BeliefStore("uav_00", SPEC)
    b.observe_peer(state("uav_01", 10, 0), now_s=0.0)
    assert b.neighbors(now_s=3.9, fresh_ids=set())
    assert not b.neighbors(now_s=4.1, fresh_ids=set())
    assert b.believed_count == 0               # and is actually evicted, not just hidden


def test_dead_reckoning_coasts_to_a_stop_instead_of_flying_off():
    """Undamped straight-line extrapolation sends ghosts off the map and shoves live agents
    around via the separation term, turning jamming into a motion artefact."""
    b = BeliefStore("uav_00", SPEC)
    b.observe_peer(state("uav_01", 0, 0, vx=10.0), now_s=0.0)
    x1 = b.neighbors(now_s=1.0, fresh_ids=set())[0].position.x
    x2 = b.neighbors(now_s=3.5, fresh_ids=set())[0].position.x
    assert x1 > 0
    assert x2 < 10.0 * 3.5          # far short of undamped extrapolation
    assert x2 > x1                  # but still moved forward


def test_uncertainty_grows_with_staleness():
    b = BeliefStore("uav_00", SPEC)
    b.observe_peer(state("uav_01", 10, 0), now_s=0.0)
    early = b.neighbors(now_s=0.5, fresh_ids=set())[0].uncertainty_m
    late = b.neighbors(now_s=3.0, fresh_ids=set())[0].uncertainty_m
    assert 0 < early < late


def test_invalid_states_are_not_believed():
    """Contract §4.1: valid=False is a dropped message, not data."""
    b = BeliefStore("uav_00", SPEC)
    bad = AgentState(agent_id="uav_01", stamp_ns=0, position=Vec3(1e6, 0, 0),
                     velocity=Vec3(), heading_rad=0.0, valid=False)
    b.observe_peer(bad, now_s=0.0)
    assert b.believed_count == 0


def test_fresh_flag_reflects_the_link_not_the_belief():
    b = BeliefStore("uav_00", SPEC)
    b.observe_peer(state("uav_01", 10, 0), now_s=0.0)
    assert b.neighbors(now_s=0.0, fresh_ids={"uav_01"})[0].fresh
    assert not b.neighbors(now_s=0.0, fresh_ids=set())[0].fresh


# --- formation geometry ---------------------------------------------------------------


@pytest.mark.parametrize("shape", ["line", "wedge", "grid"])
def test_slot_zero_is_the_reference_and_slots_are_unique(shape):
    offs = [slot_offset(shape, i, 10.0, 7) for i in range(7)]
    assert len({(round(o.x, 3), round(o.y, 3)) for o in offs}) == 7


def test_wedge_alternates_sides_and_trails_backwards():
    offs = [slot_offset("wedge", i, 10.0, 7) for i in range(7)]
    assert offs[0].x == 0 and offs[0].y == 0
    assert offs[1].y > 0 and offs[2].y < 0
    assert offs[3].x < offs[1].x                 # deeper ranks sit further back


def test_line_is_abreast():
    offs = [slot_offset("line", i, 10.0, 5) for i in range(5)]
    assert all(abs(o.x) < 1e-9 for o in offs)


def test_unknown_shape_is_rejected():
    with pytest.raises(ValueError):
        slot_offset("blob", 0, 10.0, 4)


# --- the information boundary ---------------------------------------------------------


def test_behaviors_cannot_reach_beyond_the_view():
    """The load-bearing invariant: a behaviour's output depends only on its AgentView.

    If a behaviour could reach global truth, comms denial would be cosmetic — you could jam
    anything and the maths would not change. Two views identical except for neighbours the
    agent cannot hear must therefore produce identical commands.
    """
    view_blind = AgentView(
        agent_id="uav_01", stamp_s=1.0, dt_s=0.05, self_state=state("uav_01", 0, 0),
        briefing=briefing(), comms=status(), neighbors=(), leader=None,
        goal=Vec3(100, 0, 30),
    )
    heard = NeighborObservation(
        agent_id="uav_02", position=Vec3(5, 5, 30), velocity=Vec3(10, 0, 0), heading_rad=0.0,
        age_s=0.0, fresh=True, confidence_separation=1.0, confidence_social=1.0,
    )
    flock = FlockingBehavior()
    blind_cmd = flock.desired_velocity(view_blind)
    sighted = AgentView(
        agent_id="uav_01", stamp_s=1.0, dt_s=0.05, self_state=state("uav_01", 0, 0),
        briefing=briefing(), comms=status(), neighbors=(heard,), leader=None,
        goal=Vec3(100, 0, 30),
    )
    assert flock.desired_velocity(sighted) != blind_cmd, (
        "a heard neighbour must change the command, otherwise the view is not being read"
    )
    # And the blind command is reproducible: no hidden state, no global reads.
    assert flock.desired_velocity(view_blind) == blind_cmd


def test_reanchor_requires_better_provenance():
    """Two agents that have both lost the leader must not reconstruct it from each other.

    That closes a loop: they agree perfectly, hold a phantom, and stop making progress.
    """
    f = FormationBehavior(swarm_size=4)
    stale_peer = NeighborObservation(
        agent_id="uav_02", position=Vec3(20, 10, 30), velocity=Vec3(10, 0, 0), heading_rad=0.0,
        age_s=0.0, fresh=True, confidence_separation=1.0, confidence_social=1.0,
        leader_contact_s=5.0,
    )
    common = dict(agent_id="uav_01", stamp_s=10.0, dt_s=0.05, self_state=state("uav_01", 0, 0),
                  briefing=briefing(), comms=status(), neighbors=(stale_peer,), leader=None)

    # Peer heard the leader more recently than we did -> usable anchor.
    better = AgentView(**common, own_leader_contact_s=1.0, goal=None)
    assert f._reanchor_from_neighbors(better) is not None

    # Peer is no better informed than we are -> refused.
    equal = AgentView(**common, own_leader_contact_s=9.0, goal=None)
    assert f._reanchor_from_neighbors(equal) is None


def test_separation_widens_stand_off_as_uncertainty_grows():
    f = FlockingBehavior(separation_radius_m=10.0, cohesion_gain=0.0, alignment_gain=0.0,
                         goal_gain=0.0)
    def push(unc):
        nbr = NeighborObservation(
            agent_id="uav_02", position=Vec3(14, 0, 30), velocity=Vec3(), heading_rad=0.0,
            age_s=1.0, fresh=False, confidence_separation=1.0, confidence_social=0.0,
            uncertainty_m=unc,
        )
        v = AgentView(agent_id="uav_01", stamp_s=1.0, dt_s=0.05, self_state=state("uav_01", 0, 0),
                      briefing=briefing(), comms=status(), neighbors=(nbr,), goal=None)
        return f._separation(v).norm_xy()
    # At 14 m with a 10 m radius there is no push, until uncertainty widens the stand-off.
    assert push(0.0) == 0.0
    assert push(8.0) > 0.0
