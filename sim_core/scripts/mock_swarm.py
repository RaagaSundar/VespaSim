#!/usr/bin/env python3
"""Contract mock: emit the full swarm contract with no Gazebo and no PX4.

This is an integration target for the swarm-layer track. It publishes and subscribes
exactly what interface/swarm_contract.md specifies, with agents that move and respond to
commands, so the coordination/visualisation layer can be built and rehearsed before (or
independently of) the real simulator.

    python3 sim_core/scripts/mock_swarm.py                 # 8 agents from swarm.yaml
    python3 sim_core/scripts/mock_swarm.py --count 5
    python3 sim_core/scripts/mock_swarm.py --churn 20      # add/remove an agent every 20s
    python3 sim_core/scripts/mock_swarm.py --list-topics

gz-transport discovers peers over the local network without a server, so nothing else
needs to be running.

WHAT THIS IS AND IS NOT
-----------------------
It is a faithful reproduction of the contract's *wire format, topics, rates and
semantics*. Agents accept commands, climb, hold, translate and land, and their battery
drains. If a consumer works against this, it will work against the real bridge.

It is NOT flight dynamics. Motion is a first-order kinematic approximation with no
attitude dynamics, no wind, and no autopilot. Never use it to evaluate control behaviour;
use it to develop and test everything downstream of the contract.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import signal
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gz.msgs10.battery_state_pb2 import BatteryState  # noqa: E402
from gz.msgs10.odometry_pb2 import Odometry  # noqa: E402
from gz.msgs10.stringmsg_pb2 import StringMsg  # noqa: E402
from gz.transport13 import Node  # noqa: E402

from vespa_sim import config as cfgmod  # noqa: E402

CONTRACT_VERSION = 1

STATE_HZ = 50.0
SLOW_HZ = 1.0          # battery, health, roster
GROUND_Z = -0.013      # resting z the real x500 settles to, so consumers see the same value

# Kinematics
MAX_SPEED = 4.0        # m/s
MAX_CLIMB = 2.5        # m/s
ARRIVE_EPS = 0.25      # m

# Battery: 20 min endurance, matching the real model's capacity*voltage/power_load.
ENDURANCE_S = 20 * 60
IDLE_DRAIN_FACTOR = 0.25   # disarmed drains slower


@dataclass
class MockAgent:
    agent_id: int
    model_name: str
    home: tuple            # spawn pose (x, y, z) world ENU
    x: float
    y: float
    z: float
    yaw: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    armed: bool = False
    mode: str = "AUTO.LOITER"
    target: Optional[tuple] = None
    charge_pct: float = 100.0
    state: str = "ready"
    lock: threading.Lock = field(default_factory=threading.Lock)

    @property
    def sysid(self) -> int:
        return self.agent_id + 1

    @property
    def ns(self) -> str:
        return f"/vespa/agent/{self.agent_id}"

    def step(self, dt: float) -> None:
        with self.lock:
            if self.target is None:
                self.vx = self.vy = self.vz = 0.0
            else:
                tx, ty, tz = self.target
                dx, dy, dz = tx - self.x, ty - self.y, tz - self.z
                horiz = math.hypot(dx, dy)

                if horiz > ARRIVE_EPS:
                    s = min(MAX_SPEED, horiz * 1.5)
                    self.vx, self.vy = dx / horiz * s, dy / horiz * s
                else:
                    self.vx = self.vy = 0.0

                if abs(dz) > ARRIVE_EPS:
                    self.vz = math.copysign(min(MAX_CLIMB, abs(dz) * 1.5), dz)
                else:
                    self.vz = 0.0

                if horiz <= ARRIVE_EPS and abs(dz) <= ARRIVE_EPS:
                    self.target = None
                    # Landing completes by disarming, as a real vehicle would.
                    if self.mode == "AUTO.LAND":
                        self.armed = False
                        self.mode = "AUTO.LOITER"
                    elif self.mode in ("AUTO.TAKEOFF", "OFFBOARD"):
                        self.mode = "AUTO.LOITER"

            self.x += self.vx * dt
            self.y += self.vy * dt
            self.z += self.vz * dt
            if self.z < GROUND_Z:
                self.z, self.vz = GROUND_Z, 0.0

            drain = dt / ENDURANCE_S * 100.0
            if not self.armed:
                drain *= IDLE_DRAIN_FACTOR
            self.charge_pct = max(0.0, self.charge_pct - drain)

    def apply(self, cmd: dict) -> tuple[bool, str, str]:
        name = str(cmd.get("cmd", "")).lower()
        with self.lock:
            if name == "arm":
                self.armed = True
            elif name == "disarm":
                if self.z > GROUND_Z + 0.5:
                    return False, "DENIED", "refusing to disarm while airborne"
                self.armed = False
            elif name == "takeoff":
                alt = float(cmd.get("alt", 2.5))
                self.armed = True
                self.mode = "AUTO.TAKEOFF"
                self.target = (self.x, self.y, self.home[2] + alt)
            elif name == "land":
                self.mode = "AUTO.LAND"
                self.target = (self.x, self.y, GROUND_Z)
            elif name == "hold":
                self.mode = "AUTO.LOITER"
                self.target = None
            elif name == "goto_local":
                try:
                    tx, ty, tz = float(cmd["x"]), float(cmd["y"]), float(cmd["z"])
                except KeyError as exc:
                    return False, "REJECTED_BY_BRIDGE", f"missing field {exc}"
                if not self.armed:
                    return False, "TEMPORARILY_REJECTED", "vehicle is not armed"
                self.mode = "OFFBOARD"
                self.yaw = float(cmd.get("yaw", self.yaw))
                self.target = (tx, ty, tz)
            else:
                return False, "UNSUPPORTED", f"unknown command {name!r}"
        return True, "ACCEPTED", ""

    def odometry(self) -> Odometry:
        msg = Odometry()
        now = time.time()
        msg.header.stamp.sec = int(now)
        msg.header.stamp.nsec = int((now % 1) * 1e9)
        for k, v in (("frame_id", "vespa_world"),
                     ("child_frame_id", f"{self.model_name}/base_link"),
                     ("agent_id", str(self.agent_id))):
            e = msg.header.data.add()
            e.key = k
            e.value.append(v)

        with self.lock:
            msg.pose.position.x = self.x
            msg.pose.position.y = self.y
            msg.pose.position.z = self.z
            msg.pose.orientation.w = math.cos(self.yaw / 2.0)
            msg.pose.orientation.z = math.sin(self.yaw / 2.0)
            # Contract 3.1: twist is BODY frame. Rotate the world velocity by -yaw.
            c, s = math.cos(-self.yaw), math.sin(-self.yaw)
            msg.twist.linear.x = self.vx * c - self.vy * s
            msg.twist.linear.y = self.vx * s + self.vy * c
            msg.twist.linear.z = self.vz
        return msg

    def battery(self) -> BatteryState:
        msg = BatteryState()
        now = time.time()
        msg.header.stamp.sec = int(now)
        with self.lock:
            pct = self.charge_pct
            armed = self.armed
        msg.percentage = pct
        msg.charge = 5.0 * pct / 100.0
        msg.capacity = 5.0
        msg.voltage = 13.8 + 3.0 * (pct / 100.0)
        msg.current = 18.0 if armed else 4.0
        msg.power_supply_status = (
            BatteryState.DISCHARGING if pct > 0 else BatteryState.NOT_CHARGING
        )
        return msg

    def health(self) -> dict:
        with self.lock:
            return {
                "contract_version": CONTRACT_VERSION,
                "agent_id": self.agent_id,
                "t": round(time.time(), 3),
                "mav_sysid": self.sysid,
                "link": True,
                "px4_alive": True,
                "armed": self.armed,
                "mode": self.mode,
                "position_valid": True,
                "ekf_ok": True,
                "failsafe": False,
                "battery_pct": round(self.charge_pct, 2),
            }


class MockSwarm:
    def __init__(self, cfg, agents: List[MockAgent]) -> None:
        self.cfg = cfg
        self.node = Node()
        self.agents: Dict[int, MockAgent] = {a.agent_id: a for a in agents}
        self.removed: Dict[int, MockAgent] = {}
        self._pubs: Dict[int, dict] = {}
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._roster_pub = self.node.advertise("/vespa/swarm/roster", StringMsg)
        self._next_id = max(self.agents) + 1 if self.agents else 0
        for a in self.agents.values():
            self._wire(a)

    def _wire(self, a: MockAgent) -> None:
        self._pubs[a.agent_id] = {
            "state": self.node.advertise(f"{a.ns}/state", Odometry),
            "battery": self.node.advertise(f"{a.ns}/battery", BatteryState),
            "health": self.node.advertise(f"{a.ns}/health", StringMsg),
            "ack": self.node.advertise(f"{a.ns}/cmd_ack", StringMsg),
        }
        self.node.subscribe(StringMsg, f"{a.ns}/cmd", self._make_cmd_cb(a.agent_id))

    def _make_cmd_cb(self, aid: int):
        def cb(msg: StringMsg) -> None:
            seq, name = None, ""
            try:
                cmd = json.loads(msg.data)
                if not isinstance(cmd, dict):
                    raise ValueError("payload is not a JSON object")
                seq, name = cmd.get("seq"), str(cmd.get("cmd", ""))
                agent = self.agents.get(aid)
                if agent is None:
                    accepted, result, detail = False, "REJECTED_BY_BRIDGE", "agent is gone"
                else:
                    accepted, result, detail = agent.apply(cmd)
            except Exception as exc:  # noqa: BLE001
                accepted, result, detail = False, "REJECTED_BY_BRIDGE", str(exc)

            ack = StringMsg()
            ack.data = json.dumps({
                "contract_version": CONTRACT_VERSION,
                "agent_id": aid,
                "seq": seq,
                "cmd": name,
                "accepted": accepted,
                "result": result,
                "detail": detail,
            })
            pubs = self._pubs.get(aid)
            if pubs:
                pubs["ack"].publish(ack)
            # flush: stdout is block-buffered when piped to a file or another process,
            # so without this the command log stays invisible in exactly the case where
            # someone is tailing it to watch commands land.
            print(f"  agent {aid} <- {name or '<malformed>'}: {result}"
                  f"{' - ' + detail if detail else ''}", flush=True)
        return cb

    # ---------------------------------------------------------------- lifecycle

    def add_agent(self) -> MockAgent:
        with self._lock:
            aid = self._next_id
            self._next_id += 1
            n = len(self.agents)
            home = (self.cfg.spacing * (n % 4) - 6.0, self.cfg.spacing * 2.0, 0.2)
            a = MockAgent(agent_id=aid, model_name=f"{self.cfg.model}_{aid}",
                          home=home, x=home[0], y=home[1], z=GROUND_Z, state="spawning")
            self.agents[aid] = a
            self._wire(a)
        print(f"[churn] added agent {aid}")
        threading.Timer(3.0, lambda: setattr(a, "state", "ready")).start()
        return a

    def remove_agent(self) -> Optional[int]:
        with self._lock:
            candidates = [i for i in sorted(self.agents) if len(self.agents) > 1]
            if not candidates:
                return None
            aid = candidates[-1]
            a = self.agents.pop(aid)
            a.state = "gone"
            self.removed[aid] = a
        print(f"[churn] removed agent {aid}")
        return aid

    # ---------------------------------------------------------------- loops

    def run(self, churn_period: float = 0.0) -> None:
        threading.Thread(target=self._fast_loop, daemon=True).start()
        threading.Thread(target=self._slow_loop, daemon=True).start()
        if churn_period > 0:
            threading.Thread(target=self._churn_loop, args=(churn_period,),
                             daemon=True).start()
        self._stop.wait()

    def _fast_loop(self) -> None:
        dt = 1.0 / STATE_HZ
        while not self._stop.is_set():
            t0 = time.perf_counter()
            for aid, a in list(self.agents.items()):
                a.step(dt)
                pubs = self._pubs.get(aid)
                if pubs:
                    pubs["state"].publish(a.odometry())
            time.sleep(max(0.0, dt - (time.perf_counter() - t0)))

    def _slow_loop(self) -> None:
        while not self._stop.is_set():
            entries = []
            for aid, a in list(self.agents.items()):
                pubs = self._pubs.get(aid)
                if pubs:
                    pubs["battery"].publish(a.battery())
                    hm = StringMsg()
                    hm.data = json.dumps(a.health())
                    pubs["health"].publish(hm)
                entries.append({"agent_id": aid, "model": a.model_name,
                                "sysid": a.sysid, "state": a.state})

            # Publish each removal once as `gone`, then drop it, per contract section 6.
            for aid, a in list(self.removed.items()):
                entries.append({"agent_id": aid, "model": a.model_name,
                                "sysid": a.sysid, "state": "gone"})
                del self.removed[aid]

            msg = StringMsg()
            msg.data = json.dumps({
                "contract_version": CONTRACT_VERSION,
                "t": round(time.time(), 3),
                "world": self.cfg.world,
                "model_type": self.cfg.model,
                "agents": sorted(entries, key=lambda e: e["agent_id"]),
            })
            self._roster_pub.publish(msg)
            self._stop.wait(1.0 / SLOW_HZ)

    def _churn_loop(self, period: float) -> None:
        grow = True
        while not self._stop.is_set():
            self._stop.wait(period)
            if self._stop.is_set():
                return
            if grow:
                self.add_agent()
            else:
                self.remove_agent()
            grow = not grow

    def stop(self) -> None:
        self._stop.set()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=None)
    ap.add_argument("--count", type=int, default=None)
    ap.add_argument("--churn", type=float, default=0.0,
                    help="seconds between adding/removing an agent (0 = off)")
    ap.add_argument("--list-topics", action="store_true",
                    help="print the contract surface and exit")
    args = ap.parse_args()

    cfg = cfgmod.load(args.config)
    if args.count is not None:
        cfg = dataclasses.replace(cfg, count=args.count)
        cfgmod._validate(cfg)

    if args.list_topics:
        print("publishes:")
        for i in range(cfg.count):
            print(f"  /vespa/agent/{i}/state      gz.msgs.Odometry      50 Hz")
            print(f"  /vespa/agent/{i}/battery    gz.msgs.BatteryState   1 Hz")
            print(f"  /vespa/agent/{i}/health     gz.msgs.StringMsg      1 Hz  JSON")
            print(f"  /vespa/agent/{i}/cmd_ack    gz.msgs.StringMsg      event JSON")
        print("  /vespa/swarm/roster         gz.msgs.StringMsg      1 Hz  JSON")
        print("\nsubscribes:")
        for i in range(cfg.count):
            print(f"  /vespa/agent/{i}/cmd        gz.msgs.StringMsg      event JSON")
        return 0

    agents = [
        MockAgent(agent_id=s.agent_id, model_name=s.model_name,
                  home=(s.pose.x, s.pose.y, s.pose.z),
                  x=s.pose.x, y=s.pose.y, z=GROUND_Z, yaw=s.pose.yaw)
        for s in cfg.agents
    ]
    swarm = MockSwarm(cfg, agents)

    print(f"MOCK swarm: {cfg.count} agents, world '{cfg.world}', model '{cfg.model}'")
    print("No Gazebo and no PX4 involved. Kinematic motion only, not flight dynamics.")
    print(f"\npublishing /vespa/agent/<id>/{{state,battery,health,cmd_ack}} "
          f"and /vespa/swarm/roster")
    print("subscribing /vespa/agent/<id>/cmd")
    if args.churn:
        print(f"churn: adding/removing an agent every {args.churn:g}s")
    print("\ntry:")
    print("  gz topic -e -t /vespa/swarm/roster")
    print("  gz topic -p '/vespa/agent/2/cmd' -m gz.msgs.StringMsg "
          "--req 'data: \"{\\\"seq\\\":1,\\\"cmd\\\":\\\"takeoff\\\",\\\"alt\\\":6}\"'")
    print("\nCtrl-C to stop.\n")

    def _sig(_s, _f):
        swarm.stop()

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)
    try:
        swarm.run(args.churn)
    finally:
        swarm.stop()
        print("\nmock swarm stopped.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
