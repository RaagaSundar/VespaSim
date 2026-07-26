"""Mission scripting: YAML scenario definition, parsing and validation.

A mission is the whole scenario — swarm size, coordination behaviour, route or search area,
radio parameters, and the environment constraints that change how the swarm behaves. Validation
is strict and errors name the failing key path, because a mission file with a silently ignored
typo is worse than one that refuses to load.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

import yaml

from .contract import Vec3


class MissionError(ValueError):
    """Raised when a mission file is malformed. Message always names the failing key path."""


# --- environment ----------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class DeniedZone:
    """A region where inter-agent communication range collapses.

    ``effective_range_m`` replaces the nominal radio range for any agent inside the zone.
    ``blocks_transit`` additionally cuts any link whose straight-line path crosses the zone,
    modelling a jammer sitting *between* two agents rather than only affecting endpoints.
    """

    id: str
    shape: str  # "circle" | "rect"
    effective_range_m: float
    blocks_transit: bool = True
    center: tuple[float, float] = (0.0, 0.0)
    radius_m: float = 0.0
    bounds: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)  # min_x,min_y,max_x,max_y

    def contains(self, p: Vec3) -> bool:
        if self.shape == "circle":
            return math.hypot(p.x - self.center[0], p.y - self.center[1]) <= self.radius_m
        min_x, min_y, max_x, max_y = self.bounds
        return min_x <= p.x <= max_x and min_y <= p.y <= max_y


@dataclass(frozen=True, slots=True)
class Environment:
    comms_denied_zones: tuple[DeniedZone, ...] = ()


# --- swarm / behaviour / flight -------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class SwarmSpec:
    size: int
    agent_id_prefix: str = "uav_"
    spawn_origin: tuple[float, float] = (0.0, 0.0)
    spawn_spacing_m: float = 15.0

    def agent_ids(self) -> list[str]:
        return [f"{self.agent_id_prefix}{i:02d}" for i in range(self.size)]


@dataclass(frozen=True, slots=True)
class FormationSpec:
    shape: str = "wedge"
    spacing_m: float = 14.0
    position_gain: float = 0.9
    reanchor_enabled: bool = True


@dataclass(frozen=True, slots=True)
class FlockingSpec:
    separation_gain: float = 2.4
    alignment_gain: float = 1.0
    cohesion_gain: float = 0.6
    goal_gain: float = 1.1
    separation_radius_m: float = 18.0


@dataclass(frozen=True, slots=True)
class BehaviorSpec:
    initial: str = "formation"
    formation: FormationSpec = FormationSpec()
    flocking: FlockingSpec = FlockingSpec()


@dataclass(frozen=True, slots=True)
class FlightSpec:
    cruise_speed_mps: float = 10.0
    cruise_altitude_m: float = 30.0
    max_speed_mps: float = 14.0


@dataclass(frozen=True, slots=True)
class Plan:
    """Where the swarm is going. Either a waypoint route or an area search."""

    waypoints: tuple[Vec3, ...] = ()
    search_area: tuple[float, float, float, float] | None = None
    waypoint_radius_m: float = 25.0
    loop: bool = False

    @property
    def is_search(self) -> bool:
        return self.search_area is not None


# --- comms ----------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class CommsSpec:
    """Radio and degradation parameters.

    The two belief TTLs are deliberately different — see ``behaviors/flocking.py``. The four
    timing thresholds define the degradation ladder and must be monotonically increasing.
    """

    nominal_range_m: float = 120.0
    belief_ttl_social_s: float = 1.5
    belief_ttl_separation_s: float = 4.0
    degraded_after_s: float = 0.4
    lost_link_after_s: float = 1.2
    safe_hover_after_s: float = 6.0
    recover_hold_s: float = 1.5
    heading_hold_decay_s: float = 8.0
    leader_broadcast: bool = True


# --- top level ------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Mission:
    name: str
    swarm: SwarmSpec
    behavior: BehaviorSpec
    flight: FlightSpec
    plan: Plan
    comms: CommsSpec
    environment: Environment
    description: str = ""
    source_path: str | None = None

    def spawn_positions(self) -> list[Vec3]:
        """Initial positions: a line abreast at the spawn origin, at cruise altitude."""
        ox, oy = self.swarm.spawn_origin
        n = self.swarm.size
        return [
            Vec3(
                ox,
                oy + (i - (n - 1) / 2.0) * self.swarm.spawn_spacing_m,
                self.flight.cruise_altitude_m,
            )
            for i in range(n)
        ]

    def search_lanes(self) -> list[Vec3]:
        """Per-agent search offsets, assigned offline so goal-seeking survives jamming.

        Agents are spread across the area's width; each sweeps its own lane.
        """
        if self.plan.search_area is None:
            return [Vec3()] * self.swarm.size
        min_x, min_y, max_x, max_y = self.plan.search_area
        n = self.swarm.size
        return [
            Vec3(
                min_x + (max_x - min_x) * (i + 0.5) / n,
                (min_y + max_y) / 2.0,
                self.flight.cruise_altitude_m,
            )
            for i in range(n)
        ]


# --- parsing --------------------------------------------------------------------------------


def load_mission(path: str | Path) -> Mission:
    p = Path(path)
    if not p.exists():
        raise MissionError(f"mission file not found: {p}")
    try:
        raw = yaml.safe_load(p.read_text())
    except yaml.YAMLError as exc:
        raise MissionError(f"{p}: invalid YAML: {exc}") from exc
    if not isinstance(raw, dict):
        raise MissionError(f"{p}: top level must be a mapping")
    return replace(parse_mission(raw), source_path=str(p))


def parse_mission(raw: dict[str, Any]) -> Mission:
    name = _str(raw, "name", default="unnamed mission")
    swarm = _parse_swarm(_section(raw, "swarm", required=True))
    behavior = _parse_behavior(_section(raw, "behavior"))
    flight = _parse_flight(_section(raw, "flight"))
    plan = _parse_plan(_section(raw, "mission", required=True))
    comms = _parse_comms(_section(raw, "comms"))
    environment = _parse_environment(_section(raw, "environment"))

    if behavior.initial == "flocking" and not plan.is_search and not plan.waypoints:
        raise MissionError("behavior.initial=flocking needs mission.waypoints or mission.search_area")

    return Mission(
        name=name,
        description=_str(raw, "description", default=""),
        swarm=swarm,
        behavior=behavior,
        flight=flight,
        plan=plan,
        comms=comms,
        environment=environment,
    )


def _parse_swarm(d: dict[str, Any]) -> SwarmSpec:
    size = _int(d, "swarm.size", required=True)
    if size < 1:
        raise MissionError("swarm.size must be >= 1")
    if size > 200:
        raise MissionError(f"swarm.size {size} is above the sane limit of 200")
    spawn = d.get("spawn") or {}
    origin = _xy(spawn.get("origin", [0.0, 0.0]), "swarm.spawn.origin")
    return SwarmSpec(
        size=size,
        agent_id_prefix=str(d.get("agent_id_prefix", "uav_")),
        spawn_origin=origin,
        spawn_spacing_m=float(spawn.get("spacing_m", 15.0)),
    )


def _parse_behavior(d: dict[str, Any]) -> BehaviorSpec:
    initial = str(d.get("initial", "formation")).lower()
    if initial not in ("formation", "flocking"):
        raise MissionError(f"behavior.initial must be 'formation' or 'flocking', got {initial!r}")

    f = d.get("formation") or {}
    shape = str(f.get("shape", "wedge")).lower()
    if shape not in ("line", "wedge", "grid"):
        raise MissionError(f"behavior.formation.shape must be line, wedge or grid; got {shape!r}")
    formation = FormationSpec(
        shape=shape,
        spacing_m=float(f.get("spacing_m", 14.0)),
        position_gain=float(f.get("position_gain", 0.9)),
        reanchor_enabled=bool(f.get("reanchor_enabled", True)),
    )

    k = d.get("flocking") or {}
    flocking = FlockingSpec(
        separation_gain=float(k.get("separation_gain", 2.4)),
        alignment_gain=float(k.get("alignment_gain", 1.0)),
        cohesion_gain=float(k.get("cohesion_gain", 0.6)),
        goal_gain=float(k.get("goal_gain", 1.1)),
        separation_radius_m=float(k.get("separation_radius_m", 18.0)),
    )
    return BehaviorSpec(initial=initial, formation=formation, flocking=flocking)


def _parse_flight(d: dict[str, Any]) -> FlightSpec:
    spec = FlightSpec(
        cruise_speed_mps=float(d.get("cruise_speed_mps", 10.0)),
        cruise_altitude_m=float(d.get("cruise_altitude_m", 30.0)),
        max_speed_mps=float(d.get("max_speed_mps", 14.0)),
    )
    if spec.cruise_speed_mps > spec.max_speed_mps:
        raise MissionError("flight.cruise_speed_mps cannot exceed flight.max_speed_mps")
    if spec.cruise_altitude_m <= 0:
        raise MissionError("flight.cruise_altitude_m must be positive")
    return spec


def _parse_plan(d: dict[str, Any]) -> Plan:
    wps_raw = d.get("waypoints")
    area_raw = d.get("search_area")
    if not wps_raw and not area_raw:
        raise MissionError("mission needs either 'waypoints' or 'search_area'")
    if wps_raw and area_raw:
        raise MissionError("mission cannot have both 'waypoints' and 'search_area'")

    waypoints: tuple[Vec3, ...] = ()
    if wps_raw:
        if not isinstance(wps_raw, list) or not wps_raw:
            raise MissionError("mission.waypoints must be a non-empty list")
        waypoints = tuple(
            _point(w, f"mission.waypoints[{i}]") for i, w in enumerate(wps_raw)
        )

    area = None
    if area_raw:
        if not isinstance(area_raw, dict):
            raise MissionError("mission.search_area must be a mapping with 'min' and 'max'")
        lo = _xy(area_raw.get("min"), "mission.search_area.min")
        hi = _xy(area_raw.get("max"), "mission.search_area.max")
        if hi[0] <= lo[0] or hi[1] <= lo[1]:
            raise MissionError("mission.search_area.max must be greater than .min on both axes")
        area = (lo[0], lo[1], hi[0], hi[1])

    return Plan(
        waypoints=waypoints,
        search_area=area,
        waypoint_radius_m=float(d.get("waypoint_radius_m", 25.0)),
        loop=bool(d.get("loop", False)),
    )


def _parse_comms(d: dict[str, Any]) -> CommsSpec:
    spec = CommsSpec(
        nominal_range_m=float(d.get("nominal_range_m", 120.0)),
        belief_ttl_social_s=float(d.get("belief_ttl_social_s", 1.5)),
        belief_ttl_separation_s=float(d.get("belief_ttl_separation_s", 4.0)),
        degraded_after_s=float(d.get("degraded_after_s", 0.4)),
        lost_link_after_s=float(d.get("lost_link_after_s", 1.2)),
        safe_hover_after_s=float(d.get("safe_hover_after_s", 6.0)),
        recover_hold_s=float(d.get("recover_hold_s", 1.5)),
        heading_hold_decay_s=float(d.get("heading_hold_decay_s", 8.0)),
        leader_broadcast=bool(d.get("leader_broadcast", True)),
    )
    if spec.nominal_range_m <= 0:
        raise MissionError("comms.nominal_range_m must be positive")
    # The ladder only makes sense if its rungs are in order.
    ladder = [
        ("degraded_after_s", spec.degraded_after_s),
        ("lost_link_after_s", spec.lost_link_after_s),
        ("safe_hover_after_s", spec.safe_hover_after_s),
    ]
    for (n1, v1), (n2, v2) in zip(ladder, ladder[1:]):
        if v2 <= v1:
            raise MissionError(f"comms.{n2} ({v2}) must be greater than comms.{n1} ({v1})")
    if spec.belief_ttl_separation_s < spec.belief_ttl_social_s:
        raise MissionError(
            "comms.belief_ttl_separation_s must be >= belief_ttl_social_s: collision avoidance "
            "should trust stale beliefs at least as long as cohesion does"
        )
    return spec


def _parse_environment(d: dict[str, Any]) -> Environment:
    zones_raw = d.get("comms_denied_zones") or []
    if not isinstance(zones_raw, list):
        raise MissionError("environment.comms_denied_zones must be a list")
    zones = []
    seen: set[str] = set()
    for i, z in enumerate(zones_raw):
        path = f"environment.comms_denied_zones[{i}]"
        if not isinstance(z, dict):
            raise MissionError(f"{path} must be a mapping")
        zid = str(z.get("id", f"zone_{i}"))
        if zid in seen:
            raise MissionError(f"{path}: duplicate zone id {zid!r}")
        seen.add(zid)
        shape = str(z.get("shape", "circle")).lower()
        eff = float(z.get("effective_range_m", 0.0))
        if eff < 0:
            raise MissionError(f"{path}.effective_range_m must be >= 0")
        blocks = bool(z.get("blocks_transit", True))
        if shape == "circle":
            center = _xy(z.get("center"), f"{path}.center")
            radius = float(z.get("radius_m", 0.0))
            if radius <= 0:
                raise MissionError(f"{path}.radius_m must be positive")
            zones.append(
                DeniedZone(id=zid, shape=shape, effective_range_m=eff, blocks_transit=blocks,
                           center=center, radius_m=radius)
            )
        elif shape == "rect":
            lo = _xy(z.get("min"), f"{path}.min")
            hi = _xy(z.get("max"), f"{path}.max")
            if hi[0] <= lo[0] or hi[1] <= lo[1]:
                raise MissionError(f"{path}.max must exceed .min on both axes")
            zones.append(
                DeniedZone(id=zid, shape=shape, effective_range_m=eff, blocks_transit=blocks,
                           bounds=(lo[0], lo[1], hi[0], hi[1]))
            )
        else:
            raise MissionError(f"{path}.shape must be 'circle' or 'rect', got {shape!r}")
    return Environment(comms_denied_zones=tuple(zones))


# --- small helpers --------------------------------------------------------------------------


def _section(raw: dict[str, Any], key: str, *, required: bool = False) -> dict[str, Any]:
    val = raw.get(key)
    if val is None:
        if required:
            raise MissionError(f"missing required section {key!r}")
        return {}
    if not isinstance(val, dict):
        raise MissionError(f"{key} must be a mapping")
    return val


def _str(d: dict[str, Any], key: str, *, default: str) -> str:
    return str(d.get(key, default))


def _int(d: dict[str, Any], path: str, *, required: bool = False) -> int:
    key = path.split(".")[-1]
    if key not in d:
        if required:
            raise MissionError(f"missing required field {path!r}")
        return 0
    try:
        return int(d[key])
    except (TypeError, ValueError) as exc:
        raise MissionError(f"{path} must be an integer, got {d[key]!r}") from exc


def _xy(v: Any, path: str) -> tuple[float, float]:
    if not isinstance(v, (list, tuple)) or len(v) != 2:
        raise MissionError(f"{path} must be a two-element [x, y] list, got {v!r}")
    try:
        return (float(v[0]), float(v[1]))
    except (TypeError, ValueError) as exc:
        raise MissionError(f"{path} must contain numbers, got {v!r}") from exc


def _point(v: Any, path: str) -> Vec3:
    if not isinstance(v, (list, tuple)) or len(v) not in (2, 3):
        raise MissionError(f"{path} must be [x, y] or [x, y, z], got {v!r}")
    try:
        return Vec3(float(v[0]), float(v[1]), float(v[2]) if len(v) == 3 else 0.0)
    except (TypeError, ValueError) as exc:
        raise MissionError(f"{path} must contain numbers, got {v!r}") from exc
