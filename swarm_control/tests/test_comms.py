"""Comms model: symmetry, transit blocking, worst-jammer-wins."""

from __future__ import annotations

import math

from swarm_control.comms import LEADER_NODE, CommsModel
from swarm_control.contract import Vec3
from swarm_control.mission import CommsSpec, DeniedZone


def spec(**kw) -> CommsSpec:
    return CommsSpec(nominal_range_m=100.0, **kw)


def circle(**kw) -> DeniedZone:
    base = dict(id="z", shape="circle", center=(0.0, 0.0), radius_m=50.0,
                effective_range_m=5.0, blocks_transit=True)
    return DeniedZone(**{**base, **kw})


def test_link_up_within_nominal_range():
    m = CommsModel(spec())
    assert m.link_up(Vec3(0, 0, 0), Vec3(90, 0, 0))
    assert not m.link_up(Vec3(0, 0, 0), Vec3(110, 0, 0))


def test_denial_is_symmetric():
    """A healthy agent outside the zone must not keep hearing a jammed agent inside it.

    The one-sided version of this check is the most tempting bug in the whole model: it looks
    right ("the jammed agent lost its radio") and it silently halves the effect of jamming.
    """
    m = CommsModel(spec(), (circle(blocks_transit=False),))
    inside, outside = Vec3(0, 0, 0), Vec3(60, 0, 0)
    assert m.link_up(inside, outside) == m.link_up(outside, inside)
    assert not m.link_up(inside, outside)


def test_transit_blocking_cuts_links_crossing_the_zone():
    """Two healthy endpoints, but the path runs through the jammer.

    Nominal range is set well above the 120 m endpoint separation so that the only thing the
    assertion can be measuring is transit blocking, not plain range falloff.
    """
    wide = CommsSpec(nominal_range_m=200.0)
    a, b = Vec3(-60, 0, 0), Vec3(60, 0, 0)
    assert not CommsModel(wide, (circle(blocks_transit=True),)).link_up(a, b)
    # Same geometry, transit disabled: endpoints are clear so the link survives.
    assert CommsModel(wide, (circle(blocks_transit=False),)).link_up(a, b)


def test_transit_blocking_leaves_links_that_miss_the_zone():
    m = CommsModel(spec(), (circle(radius_m=20.0),))
    assert m.link_up(Vec3(-40, 60, 0), Vec3(40, 60, 0))


def test_worst_overlapping_jammer_wins():
    zones = (
        circle(id="mild", effective_range_m=40.0),
        circle(id="harsh", effective_range_m=3.0),
    )
    radio = CommsModel(spec(), zones).radio_at(Vec3(0, 0, 0))
    assert radio.effective_range_m == 3.0
    assert radio.zone_id == "harsh"


def test_rect_zone_containment_and_transit():
    rect = DeniedZone(id="r", shape="rect", bounds=(0.0, 0.0, 10.0, 10.0),
                      effective_range_m=1.0, blocks_transit=True)
    m = CommsModel(spec(), (rect,))
    assert rect.contains(Vec3(5, 5, 0))
    assert not rect.contains(Vec3(15, 5, 0))
    assert not m.link_up(Vec3(-10, 5, 0), Vec3(20, 5, 0))   # crosses the box
    assert m.link_up(Vec3(-10, 50, 0), Vec3(20, 50, 0))     # passes well clear


def test_graph_is_undirected_and_leader_is_a_node():
    m = CommsModel(spec())
    g = m.build_graph({"a": Vec3(0, 0, 0), "b": Vec3(10, 0, 0)}, leader_position=Vec3(5, 0, 0))
    assert "b" in g.neighbors["a"] and "a" in g.neighbors["b"]
    assert g.hears_leader("a") and g.hears_leader("b")
    assert LEADER_NODE not in g.agent_peers("a")


def test_jammed_leader_silences_the_whole_formation():
    """The leader broadcast originates at the lead ship, so it can itself be jammed."""
    m = CommsModel(spec(), (circle(radius_m=30.0, effective_range_m=2.0),))
    positions = {f"uav_{i}": Vec3(-60 - i * 10, 0, 0) for i in range(4)}
    g = m.build_graph(positions, leader_position=Vec3(0, 0, 0))  # leader sits in the zone
    assert not any(g.hears_leader(a) for a in positions)
    # ...while the agents outside it still hear each other.
    assert g.agent_peers("uav_0")
