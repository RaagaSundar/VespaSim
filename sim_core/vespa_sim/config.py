"""Swarm configuration loading, validation, and formation geometry.

Everything about a swarm run is derived from sim_core/config/swarm.yaml. This module turns
that file into a validated SwarmConfig plus one AgentSpec per agent, and is the only place
that knows how a formation type maps to spawn poses.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import List, Sequence

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = REPO_ROOT / "sim_core" / "config" / "swarm.yaml"

# The x500 rotor span is ~0.7 m tip to tip. Anything below this and agents spawn
# interpenetrating, which the physics engine resolves by launching them at each other.
MIN_SPACING_M = 1.0


class ConfigError(ValueError):
    """Raised when swarm.yaml is malformed or self-inconsistent."""


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    z: float
    yaw: float = 0.0

    def as_px4_model_pose(self) -> str:
        """PX4's PX4_GZ_MODEL_POSE format: 'x,y,z,roll,pitch,yaw'."""
        return f"{self.x},{self.y},{self.z},0,0,{self.yaw}"


@dataclass(frozen=True)
class AgentSpec:
    """One agent. agent_id is the single integer that ties everything together."""

    agent_id: int
    model_name: str  # gz model name, e.g. vespa_x500_3
    pose: Pose

    @property
    def sysid(self) -> int:
        """MAVLink system id. PX4 sets MAV_SYS_ID = instance + 1 (rcS line 140)."""
        return self.agent_id + 1

    @property
    def ns(self) -> str:
        """Contract topic namespace."""
        return f"/vespa/agent/{self.agent_id}"


@dataclass(frozen=True)
class SwarmConfig:
    count: int
    model: str
    world: str
    formation_type: str
    spacing: float
    origin: Sequence[float]
    columns: int
    radius: float
    positions: Sequence[Sequence[float]]
    yaw: float
    px4_autostart: int
    stagger_seconds: float
    ready_timeout_s: float
    headless: bool
    real_time_factor: float

    @property
    def agents(self) -> List[AgentSpec]:
        poses = _formation_poses(self)
        return [
            AgentSpec(agent_id=i, model_name=f"{self.model}_{i}", pose=poses[i])
            for i in range(self.count)
        ]


def load(path: Path | str | None = None) -> SwarmConfig:
    path = Path(path) if path else DEFAULT_CONFIG
    if not path.is_file():
        raise ConfigError(f"config not found: {path}")

    with path.open("r", encoding="utf-8") as fh:
        raw = yaml.safe_load(fh) or {}

    swarm = raw.get("swarm") or {}
    formation = raw.get("formation") or {}
    px4 = raw.get("px4") or {}
    sim = raw.get("sim") or {}

    cfg = SwarmConfig(
        count=int(swarm.get("count", 0)),
        model=str(swarm.get("model", "vespa_x500")),
        world=str(swarm.get("world", "vespa_swarm")),
        formation_type=str(formation.get("type", "grid")).lower(),
        spacing=float(formation.get("spacing", 4.0)),
        origin=list(formation.get("origin", [0.0, 0.0, 0.2])),
        columns=int(formation.get("columns", 4)),
        radius=float(formation.get("radius", 10.0)),
        positions=list(formation.get("positions", []) or []),
        yaw=float(formation.get("yaw", 0.0)),
        px4_autostart=int(px4.get("autostart", 4001)),
        stagger_seconds=float(px4.get("stagger_seconds", 2.5)),
        ready_timeout_s=float(px4.get("ready_timeout_s", 90)),
        headless=bool(px4.get("headless", True)),
        real_time_factor=float(sim.get("real_time_factor", 1.0)),
    )
    _validate(cfg)
    return cfg


def _validate(cfg: SwarmConfig) -> None:
    if cfg.count < 1:
        raise ConfigError(f"swarm.count must be >= 1, got {cfg.count}")

    if len(cfg.origin) != 3:
        raise ConfigError(f"formation.origin must be [x, y, z], got {cfg.origin!r}")

    valid_types = {"grid", "line", "circle", "explicit"}
    if cfg.formation_type not in valid_types:
        raise ConfigError(
            f"formation.type must be one of {sorted(valid_types)}, got {cfg.formation_type!r}"
        )

    if cfg.formation_type == "explicit":
        if len(cfg.positions) != cfg.count:
            raise ConfigError(
                f"formation.type=explicit needs exactly swarm.count ({cfg.count}) entries in "
                f"formation.positions, got {len(cfg.positions)}"
            )
        for i, p in enumerate(cfg.positions):
            if len(p) != 3:
                raise ConfigError(f"formation.positions[{i}] must be [x, y, z], got {p!r}")
    else:
        if cfg.spacing < MIN_SPACING_M:
            raise ConfigError(
                f"formation.spacing {cfg.spacing} m is below the {MIN_SPACING_M} m minimum; "
                "agents would spawn interpenetrating"
            )

    if cfg.formation_type == "grid" and cfg.columns < 1:
        raise ConfigError(f"formation.columns must be >= 1, got {cfg.columns}")

    # Catch pairwise collisions for every formation type, including explicit.
    _assert_no_overlaps(_formation_poses(cfg))


def _assert_no_overlaps(poses: Sequence[Pose]) -> None:
    for i in range(len(poses)):
        for j in range(i + 1, len(poses)):
            a, b = poses[i], poses[j]
            d = math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))
            if d < MIN_SPACING_M:
                raise ConfigError(
                    f"agents {i} and {j} are {d:.2f} m apart, closer than the "
                    f"{MIN_SPACING_M} m minimum"
                )


def _formation_poses(cfg: SwarmConfig) -> List[Pose]:
    ox, oy, oz = (float(v) for v in cfg.origin)
    n, yaw = cfg.count, cfg.yaw

    if cfg.formation_type == "explicit":
        return [Pose(float(p[0]), float(p[1]), float(p[2]), yaw) for p in cfg.positions]

    if cfg.formation_type == "line":
        return [Pose(ox + i * cfg.spacing, oy, oz, yaw) for i in range(n)]

    if cfg.formation_type == "circle":
        # Evenly spaced around a circle centred on origin, starting at +x.
        return [
            Pose(
                ox + cfg.radius * math.cos(2 * math.pi * i / n),
                oy + cfg.radius * math.sin(2 * math.pi * i / n),
                oz,
                yaw,
            )
            for i in range(n)
        ]

    # grid: fill along +x for `columns`, then step to the next row along +y.
    # Centred on origin so the swarm grows symmetrically rather than off to one corner.
    cols = cfg.columns
    rows = math.ceil(n / cols)
    half_w = (cols - 1) * cfg.spacing / 2.0
    half_h = (rows - 1) * cfg.spacing / 2.0
    poses = []
    for i in range(n):
        r, c = divmod(i, cols)
        poses.append(Pose(ox + c * cfg.spacing - half_w, oy + r * cfg.spacing - half_h, oz, yaw))
    return poses
