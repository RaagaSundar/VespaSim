"""Render the swarm world SDF from the Jinja template.

This is the fixed-size templating path: every agent is baked into the world at its
formation pose. The runtime spawn/despawn path (spawn.py) reuses the same model.
"""

from __future__ import annotations

import os
from pathlib import Path

from jinja2 import Environment, FileSystemLoader, StrictUndefined

from .config import REPO_ROOT, SwarmConfig

TEMPLATE_DIR = REPO_ROOT / "worlds"
TEMPLATE_NAME = "vespa_swarm.sdf.jinja"
GENERATED_DIR = REPO_ROOT / "worlds" / "generated"

# PX4's default world origin (Zurich). Any lat/lon works, but PX4's EKF and the NavSat
# sensor both need spherical coordinates to exist or there is never a GPS fix.
DEFAULT_LAT = 47.397971057728974
DEFAULT_LON = 8.546163739800146
DEFAULT_ELEV = 0.0


def render(cfg: SwarmConfig) -> str:
    env = Environment(
        loader=FileSystemLoader(str(TEMPLATE_DIR)),
        undefined=StrictUndefined,  # fail loudly on a typo'd variable rather than emitting ""
        trim_blocks=True,
        lstrip_blocks=True,
        keep_trailing_newline=True,
    )
    template = env.get_template(TEMPLATE_NAME)

    agents = cfg.agents
    # Ground plane sized to comfortably contain the formation.
    extent = max(
        (max(abs(a.pose.x) for a in agents) if agents else 0.0),
        (max(abs(a.pose.y) for a in agents) if agents else 0.0),
    )
    ground_size = max(500.0, extent * 4.0)

    return template.render(
        world=cfg.world,
        model=cfg.model,
        agents=agents,
        real_time_factor=cfg.real_time_factor,
        latitude_deg=DEFAULT_LAT,
        longitude_deg=DEFAULT_LON,
        elevation=DEFAULT_ELEV,
        ground_size=f"{ground_size:.0f}",
    )


def write(cfg: SwarmConfig, out_path: Path | None = None) -> Path:
    out_path = out_path or (GENERATED_DIR / f"{cfg.world}.sdf")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(render(cfg), encoding="utf-8")
    return out_path


def resource_path(px4_dir: Path | str | None = None) -> str:
    """Build GZ_SIM_RESOURCE_PATH so gz can resolve our models and PX4's.

    Our vespa_x500 does `<include><uri>model://x500_base</uri></include>`, and x500_base
    lives in PX4's tree, so BOTH directories must be on the path or the world loads with
    an empty model and no sensors.
    """
    px4 = Path(px4_dir) if px4_dir else Path(os.path.expanduser("~/PX4-Autopilot"))
    parts = [
        str(REPO_ROOT / "models"),
        str(px4 / "Tools" / "simulation" / "gz" / "models"),
        str(px4 / "Tools" / "simulation" / "gz" / "worlds"),
    ]
    existing = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    if existing:
        parts.append(existing)
    return ":".join(parts)
