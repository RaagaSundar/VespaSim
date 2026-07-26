#!/usr/bin/env python3
"""Render the swarm world SDF from sim_core/config/swarm.yaml.

    python3 sim_core/scripts/gen_world.py [--config PATH] [--count N] [--print-ports]
"""

from __future__ import annotations

import argparse
import dataclasses
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vespa_sim import config as cfgmod  # noqa: E402
from vespa_sim import ports as portsmod  # noqa: E402
from vespa_sim import world as worldmod  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config", default=None, help="path to swarm.yaml")
    ap.add_argument("--count", type=int, default=None, help="override swarm.count")
    ap.add_argument("--out", default=None, help="output SDF path")
    ap.add_argument("--print-ports", action="store_true", help="show the port map")
    args = ap.parse_args()

    try:
        cfg = cfgmod.load(args.config)
        if args.count is not None:
            cfg = dataclasses.replace(cfg, count=args.count)
            cfgmod._validate(cfg)  # re-validate: the override can create overlaps
    except cfgmod.ConfigError as exc:
        print(f"config error: {exc}", file=sys.stderr)
        return 2

    out = worldmod.write(cfg, Path(args.out) if args.out else None)

    print(f"world       : {cfg.world}")
    print(f"model       : {cfg.model}")
    print(f"agents      : {cfg.count} ({cfg.formation_type} formation, {cfg.spacing} m spacing)")
    print(f"written     : {out}")
    print(f"resource pth: {worldmod.resource_path()}")
    print()
    print("agent  model_name          pose (x, y, z)")
    for a in cfg.agents:
        print(
            f"{a.agent_id:>5}  {a.model_name:<18}  "
            f"({a.pose.x:7.2f}, {a.pose.y:7.2f}, {a.pose.z:5.2f})"
        )

    if args.print_ports:
        print()
        print(portsmod.describe(cfg.count))
        try:
            portsmod.assert_route_is_unique(cfg.count, portsmod.CommandRoute.OFFBOARD_LOCAL)
            print("\nroute 'offboard_local' addresses all agents uniquely.")
        except RuntimeError as exc:
            print(f"\nPORT ROUTE PROBLEM: {exc}", file=sys.stderr)
            return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
