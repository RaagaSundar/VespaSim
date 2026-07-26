"""Mission loading and validation.

A mission file with a silently ignored typo is worse than one that refuses to load, so these
tests are mostly about what gets *rejected*.
"""

from __future__ import annotations

import pytest

from swarm_control.mission import MissionError, load_mission, parse_mission

MISSIONS = ["patrol_jammer", "formation_demo", "search_flock"]


def base(**over):
    d = {"swarm": {"size": 3}, "mission": {"waypoints": [[0, 0], [100, 0]]}}
    for k, v in over.items():
        d[k] = v
    return d


@pytest.mark.parametrize("name", MISSIONS)
def test_shipped_missions_load(name):
    m = load_mission(f"missions/{name}.yaml")
    assert m.swarm.size > 0
    assert m.plan.waypoints or m.plan.search_area
    assert m.source_path.endswith(f"{name}.yaml")


def test_zones_are_parsed_with_their_denial_parameters():
    m = load_mission("missions/patrol_jammer.yaml")
    zones = {z.id: z for z in m.environment.comms_denied_zones}
    assert zones["jammer_alpha"].effective_range_m < m.behavior.formation.spacing_m, (
        "the hard jammer must cut below slot spacing or no link actually drops"
    )
    assert zones["jammer_alpha"].blocks_transit
    assert not zones["jammer_bravo"].blocks_transit
    assert zones["jammer_bravo"].shape == "rect"


@pytest.mark.parametrize(
    "bad, fragment",
    [
        (base(comms={"degraded_after_s": 0.9, "lost_link_after_s": 0.2}), "must be greater"),
        (base(comms={"belief_ttl_social_s": 4.0, "belief_ttl_separation_s": 1.0}),
         "collision avoidance"),
        (base(behavior={"formation": {"shape": "blob"}}), "line, wedge or grid"),
        (base(behavior={"initial": "swarming"}), "formation' or 'flocking"),
        ({"swarm": {"size": 3}, "mission": {}}, "waypoints"),
        ({"swarm": {"size": 3},
          "mission": {"waypoints": [[0, 0]], "search_area": {"min": [0, 0], "max": [1, 1]}}},
         "cannot have both"),
        ({"mission": {"waypoints": [[0, 0]]}}, "swarm"),
        (base(swarm={"size": 0}), "size must be"),
        (base(flight={"cruise_speed_mps": 30, "max_speed_mps": 10}), "cannot exceed"),
        (base(mission={"search_area": {"min": [10, 10], "max": [0, 0]}}), "greater than"),
        (base(environment={"comms_denied_zones": [
            {"id": "a", "center": [0, 0], "radius_m": 5, "effective_range_m": 1},
            {"id": "a", "center": [1, 1], "radius_m": 5, "effective_range_m": 1}]}),
         "duplicate"),
        (base(environment={"comms_denied_zones": [
            {"id": "z", "shape": "hexagon", "effective_range_m": 1}]}), "circle' or 'rect"),
    ],
)
def test_malformed_missions_are_rejected(bad, fragment):
    with pytest.raises(MissionError) as exc:
        parse_mission(bad)
    assert fragment in str(exc.value)


def test_missing_file_is_a_mission_error():
    with pytest.raises(MissionError):
        load_mission("missions/does_not_exist.yaml")


def test_spawn_positions_match_swarm_size_and_altitude():
    m = load_mission("missions/patrol_jammer.yaml")
    pos = m.spawn_positions()
    assert len(pos) == m.swarm.size
    assert all(p.z == m.flight.cruise_altitude_m for p in pos)
