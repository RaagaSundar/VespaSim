#!/usr/bin/env python3
"""Run the contract bridge for the configured swarm.

    python3 sim_core/scripts/run_bridge.py [--config PATH] [--count N] [--route ROUTE]

Expects a gz server already running the generated world. Runs until interrupted.
"""

from __future__ import annotations

import argparse
import dataclasses
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vespa_sim import config as cfgmod  # noqa: E402
from vespa_sim import ports as portsmod  # noqa: E402
from vespa_sim.bridge import HAVE_PYMAVLINK, Bridge  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config", default=None)
    ap.add_argument("--count", type=int, default=None)
    ap.add_argument(
        "--route",
        default=portsmod.CommandRoute.OFFBOARD_LOCAL.value,
        choices=[r.value for r in portsmod.CommandRoute],
    )
    args = ap.parse_args()

    cfg = cfgmod.load(args.config)
    if args.count is not None:
        cfg = dataclasses.replace(cfg, count=args.count)

    route = portsmod.CommandRoute(args.route)
    # Refuse to start on a route that cannot address every agent, rather than silently
    # mis-attributing telemetry once the 14549 clamp kicks in at instance 10.
    try:
        portsmod.assert_route_is_unique(cfg.count, route)
    except RuntimeError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    if not HAVE_PYMAVLINK:
        print("WARNING: pymavlink is not installed. Running in degraded mode: state and "
              "battery will republish, but no command can reach an autopilot.",
              file=sys.stderr)

    bridge = Bridge(world=cfg.world, model=cfg.model, specs=cfg.agents, route=route)
    bridge.start()

    print(f"bridge up: {cfg.count} agents, world '{cfg.world}', route '{route.value}'")
    for a in cfg.agents:
        p = portsmod.for_agent(a.agent_id)
        print(f"  agent {a.agent_id:>2}  {a.model_name:<16} sysid={a.sysid:<3} "
              f"mavlink={p.connection_string(route)}")
    print("\npublishing /vespa/agent/<id>/{state,battery,health,cmd_ack} "
          "and /vespa/swarm/roster")
    print("subscribing /vespa/agent/<id>/cmd")
    print("Ctrl-C to stop.")

    stop = False

    def _sig(_signum, _frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    try:
        while not stop:
            time.sleep(0.5)
    finally:
        bridge.stop()
        print("bridge stopped.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
