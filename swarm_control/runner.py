"""Entry point: load a mission, wire the pieces together, run the loop.

    python -m swarm_control.runner missions/patrol_jammer.yaml

Adding ``--dashboard`` also serves the live top-down view on http://127.0.0.1:8000.

The runner owns the clock. Everything downstream is stepped explicitly rather than running on
its own timer, which keeps a run reproducible: same mission and seed, same trajectory. That
matters for demonstrating comms degradation, because "the formation broke up" is only a useful
claim if it breaks up the same way twice.
"""

from __future__ import annotations

import argparse
import asyncio
import math
import time
from typing import Any

from .comms import LEADER_NODE
from .controller import SwarmController
from .mission import Mission, load_mission
from .testing import MockPlant, PlantParams
from .transport import Transport, make_transport
from .view import CommsState


class SimulationRunner:
    """Mock plant + controller on one clock. Also the dashboard's data source."""

    def __init__(
        self,
        mission: Mission,
        *,
        transport_kind: str = "local",
        rate_hz: float = 20.0,
        seed: int = 0,
    ) -> None:
        self.mission = mission
        self.rate_hz = rate_hz
        self.dt = 1.0 / rate_hz
        self.transport: Transport = make_transport(transport_kind)
        self.plant = MockPlant(
            self.transport,
            mission.swarm.agent_ids(),
            mission.spawn_positions(),
            PlantParams(
                max_speed_mps=mission.flight.max_speed_mps,
                max_accel_mps2=6.0,
            ),
            seed=seed,
        )
        self.controller = SwarmController(self.transport, mission)
        self._started = False
        self._stop = False

    async def start(self) -> None:
        if self._started:
            return
        await self.transport.start()
        self.plant.attach()
        self.controller.attach()
        await self.plant.publish_roster()
        self._started = True

    async def step(self) -> None:
        """One simulation tick: plant publishes state, controller answers with commands."""
        await self.plant.step(self.dt)
        await self.controller.tick(self.dt)

    async def run(self, duration_s: float | None = None, *, realtime: bool = True) -> None:
        await self.start()
        ticks = math.inf if duration_s is None else int(duration_s * self.rate_hz)
        i = 0
        next_wall = time.perf_counter()
        while i < ticks and not self._stop:
            await self.step()
            i += 1
            if realtime:
                next_wall += self.dt
                delay = next_wall - time.perf_counter()
                if delay > 0:
                    await asyncio.sleep(delay)
                else:
                    next_wall = time.perf_counter()
            else:
                await asyncio.sleep(0)

    def stop(self) -> None:
        self._stop = True

    # --- telemetry ---------------------------------------------------------------------

    def static_snapshot(self) -> dict[str, Any]:
        """Mission data that never changes. Sent once when a dashboard client connects."""
        m = self.mission
        return {
            "name": m.name,
            "description": m.description,
            "swarm_size": m.swarm.size,
            "cruise_altitude_m": m.flight.cruise_altitude_m,
            "nominal_range_m": m.comms.nominal_range_m,
            "waypoints": [[w.x, w.y] for w in self.controller._route],
            "loop": m.plan.loop,
            "search_area": list(m.plan.search_area) if m.plan.search_area else None,
            "zones": [
                {
                    "id": z.id,
                    "shape": z.shape,
                    "center": list(z.center),
                    "radius_m": z.radius_m,
                    "bounds": list(z.bounds),
                    "effective_range_m": z.effective_range_m,
                    "blocks_transit": z.blocks_transit,
                }
                for z in m.environment.comms_denied_zones
            ],
            "ladder": {
                "degraded_after_s": m.comms.degraded_after_s,
                "lost_link_after_s": m.comms.lost_link_after_s,
                "safe_hover_after_s": m.comms.safe_hover_after_s,
                "recover_hold_s": m.comms.recover_hold_s,
            },
        }

    def snapshot(self) -> dict[str, Any]:
        """Live state for one dashboard frame."""
        c = self.controller
        truth = c.truth()
        graph = c.graph

        agents = []
        for aid, rt in c.agents.items():
            st = truth.get(aid)
            if st is None:
                continue
            status = rt.last_status
            fresh_peers = graph.agent_peers(aid)
            # Ghosts: beliefs this agent is dead-reckoning because it cannot hear the source.
            # Only stale ones are sent — the divergence between a ghost and the true position
            # is the visual proof that jamming changed what the agent knows.
            ghosts = [
                {"id": n.agent_id, "x": n.position.x, "y": n.position.y,
                 "age": round(n.age_s, 2), "unc": round(n.uncertainty_m, 1)}
                for n in rt.belief.neighbors(c.now_s, fresh_peers)
                if not n.fresh
            ]
            agents.append({
                "id": aid,
                "slot": rt.slot_index,
                "x": st.position.x, "y": st.position.y, "z": st.position.z,
                "heading": st.heading_rad,
                "speed": st.velocity.norm_xy(),
                "state": status.state.value if status else CommsState.NOMINAL.value,
                "reason": status.reason if status else "",
                "range_m": status.effective_range_m if status else 0.0,
                "in_zone": status.in_denied_zone if status else False,
                "zone": status.denied_zone_id if status else None,
                "fresh_links": len(fresh_peers),
                "believed": rt.belief.believed_count,
                "blind_s": round(status.time_since_any_contact_s, 2) if status else 0.0,
                "hears_leader": graph.hears_leader(aid),
                "frozen_heading": rt.degradation.frozen_heading_rad,
                "battery": round(st.health.battery_pct, 1),
                "ghosts": ghosts,
            })

        links = []
        seen: set[tuple[str, str]] = set()
        for node, peers in graph.neighbors.items():
            for peer in peers:
                if node == LEADER_NODE or peer == LEADER_NODE:
                    continue
                key = (node, peer) if node < peer else (peer, node)
                if key not in seen:
                    seen.add(key)
                    links.append(list(key))

        return {
            "t": round(c.now_s, 2),
            "behavior": c.behavior_name,
            "shape": c.formation_shape,
            "leader": {
                "x": c.leader.position.x,
                "y": c.leader.position.y,
                "heading": c.leader.heading_rad,
                "s": round(c.leader.s, 1),
                "path_len": round(c.path.length, 1),
            },
            "agents": agents,
            "links": links,
            "leader_links": sorted(graph.agent_peers(LEADER_NODE)),
            "counts": c.state_counts(),
            "link_count": len(links),
        }


# --- CLI ------------------------------------------------------------------------------------


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(prog="swarm_control.runner", description=__doc__)
    p.add_argument("mission", help="path to a mission YAML file")
    p.add_argument("--dashboard", action="store_true", help="serve the live dashboard")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8000)
    p.add_argument("--rate", type=float, default=20.0, help="simulation rate in Hz")
    p.add_argument("--duration", type=float, default=None, help="stop after N seconds")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--fast", action="store_true", help="run as fast as possible, no realtime pacing")
    return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = _parse_args(argv)
    mission = load_mission(args.mission)
    runner = SimulationRunner(mission, rate_hz=args.rate, seed=args.seed)

    print(f"mission : {mission.name}")
    print(f"swarm   : {mission.swarm.size} agents, {mission.behavior.initial}"
          f" ({mission.behavior.formation.shape})")
    zones = mission.environment.comms_denied_zones
    print(f"zones   : {', '.join(z.id for z in zones) if zones else 'none'}")

    if args.dashboard:
        from dashboard.server import serve

        print(f"dashboard: http://{args.host}:{args.port}")
        return serve(runner, host=args.host, port=args.port, realtime=not args.fast)

    asyncio.run(_run_headless(runner, args.duration or 30.0, realtime=not args.fast))
    return 0


async def _run_headless(runner: SimulationRunner, duration: float, *, realtime: bool) -> None:
    await runner.start()
    ticks = int(duration * runner.rate_hz)
    report_every = int(runner.rate_hz * 2)
    for i in range(ticks):
        await runner.step()
        if i % report_every == 0:
            snap = runner.snapshot()
            counts = {k: v for k, v in snap["counts"].items() if v}
            print(f"t={snap['t']:6.1f}s  links={snap['link_count']:3d}  {counts}")
        if realtime:
            await asyncio.sleep(runner.dt)


if __name__ == "__main__":
    raise SystemExit(main())
