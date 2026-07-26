#!/usr/bin/env python3
"""Verify the bridge publishes and subscribes exactly what the contract specifies.

Boots gz, runs the bridge in-process, and checks every contract topic. PX4 is NOT
required: without it the health topic must report link=false and commands must come back
with an explicit rejection ack rather than vanishing.

    python3 sim_core/scripts/test_contract_topics.py

Exit 0 = pass.
"""

from __future__ import annotations

import dataclasses
import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gz.msgs10.battery_state_pb2 import BatteryState  # noqa: E402
from gz.msgs10.odometry_pb2 import Odometry  # noqa: E402
from gz.msgs10.stringmsg_pb2 import StringMsg  # noqa: E402
from gz.transport13 import Node  # noqa: E402

from vespa_sim import config as cfgmod  # noqa: E402
from vespa_sim import world as worldmod  # noqa: E402
from vespa_sim.bridge import Bridge  # noqa: E402

N = 4
failures: list[str] = []


def fail(msg: str) -> None:
    print(f"FAIL: {msg}", file=sys.stderr)
    failures.append(msg)


def ok(msg: str) -> None:
    print(f"  ok: {msg}")


def wait_for(predicate, timeout: float, interval: float = 0.25) -> bool:
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(interval)
    return False


def main() -> int:
    if subprocess.run(["pgrep", "-x", "gz"], capture_output=True).returncode == 0:
        print("gz already running; refusing to test against stale state "
              "(pkill -9 -x gz)", file=sys.stderr)
        return 1

    cfg = dataclasses.replace(cfgmod.load(), count=N)
    sdf = worldmod.write(cfg)
    env = dict(os.environ)
    env["GZ_SIM_RESOURCE_PATH"] = worldmod.resource_path()

    proc = subprocess.Popen(
        ["gz", "sim", "-s", "-r", "-v", "2", str(sdf)],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        preexec_fn=os.setsid,
    )
    bridge = None
    try:
        node = Node()
        if not wait_for(
            lambda: f"/model/{cfg.model}_0/odometry" in node.topic_list(), 60
        ):
            fail("gz world never produced agent odometry")
            return 1

        bridge = Bridge(world=cfg.world, model=cfg.model, specs=cfg.agents)
        bridge.start()
        time.sleep(1.0)

        # ---------------- collectors ----------------
        states: dict[int, Odometry] = {}
        batts: dict[int, BatteryState] = {}
        healths: dict[int, dict] = {}
        acks: list[dict] = []
        roster: list[dict] = []
        lock = threading.Lock()

        def mk_state(i):
            def cb(msg: Odometry):
                with lock:
                    states[i] = msg
            return cb

        def mk_batt(i):
            def cb(msg: BatteryState):
                with lock:
                    batts[i] = msg
            return cb

        def mk_health(i):
            def cb(msg: StringMsg):
                with lock:
                    healths[i] = json.loads(msg.data)
            return cb

        def ack_cb(msg: StringMsg):
            with lock:
                acks.append(json.loads(msg.data))

        def roster_cb(msg: StringMsg):
            with lock:
                roster.append(json.loads(msg.data))

        for i in range(N):
            node.subscribe(Odometry, f"/vespa/agent/{i}/state", mk_state(i))
            node.subscribe(BatteryState, f"/vespa/agent/{i}/battery", mk_batt(i))
            node.subscribe(StringMsg, f"/vespa/agent/{i}/health", mk_health(i))
        node.subscribe(StringMsg, "/vespa/agent/0/cmd_ack", ack_cb)
        node.subscribe(StringMsg, "/vespa/swarm/roster", roster_cb)

        print(f"\n=== contract state topics ({N} agents) ===")
        if not wait_for(lambda: len(states) == N, 30):
            fail(f"only {len(states)}/{N} agents published /vespa/agent/<id>/state: "
                 f"got {sorted(states)}")
        else:
            ok(f"all {N} agents publish /vespa/agent/<id>/state")

        # Positions must match the formation and differ between agents.
        expected = {a.agent_id: a.pose for a in cfg.agents}
        with lock:
            seen_xy = {}
            for i, msg in states.items():
                x, y = msg.pose.position.x, msg.pose.position.y
                seen_xy[i] = (round(x, 2), round(y, 2))
                want = expected[i]
                if abs(x - want.x) > 0.5 or abs(y - want.y) > 0.5:
                    fail(f"agent {i} state x,y = ({x:.2f},{y:.2f}) but formation says "
                         f"({want.x:.2f},{want.y:.2f})")
            if len(set(seen_xy.values())) != len(seen_xy):
                fail(f"agents report duplicate positions: {seen_xy}")
            else:
                ok(f"each agent reports its own formation position: {seen_xy}")

            # agent_id must ride in the header per contract 3.1.
            # NOTE: not a for/else here. `else` on a for loop fires whenever the loop
            # completes without `break`, i.e. always, which would print "ok" even for a
            # header that failed the check.
            header_bad = False
            for i, msg in states.items():
                tags = {d.key: list(d.value) for d in msg.header.data}
                if tags.get("agent_id") != [str(i)]:
                    header_bad = True
                    fail(f"agent {i} state header agent_id={tags.get('agent_id')!r}, "
                         f"expected ['{i}']")
            if not header_bad:
                ok("agent_id present in every state header")

        print("\n=== contract battery topic ===")
        if not wait_for(lambda: len(batts) == N, 20):
            fail(f"only {len(batts)}/{N} agents published battery")
        else:
            with lock:
                pcts = {i: round(m.percentage, 1) for i, m in batts.items()}
            bad = {i: p for i, p in pcts.items() if not (1.5 < p <= 100.0)}
            if bad:
                fail(f"battery percentage outside the contract's 0..100 scale: {bad}")
            else:
                ok(f"battery on 0..100 scale: {pcts}")

        print("\n=== contract health topic (PX4 absent => link must be false) ===")
        if not wait_for(lambda: len(healths) == N, 20):
            fail(f"only {len(healths)}/{N} agents published health")
        else:
            with lock:
                h0 = healths[0]
            required = {"contract_version", "agent_id", "t", "mav_sysid", "link",
                        "px4_alive", "armed", "mode", "position_valid", "ekf_ok",
                        "failsafe", "battery_pct"}
            missing = required - set(h0)
            if missing:
                fail(f"health payload missing contract fields: {sorted(missing)}")
            else:
                ok(f"health carries all contract fields (agent 0 link={h0['link']})")
            if h0["link"] is not False:
                fail("health reports link=true with no PX4 running; that is wrong")
            else:
                ok("link=false correctly reported with no autopilot present")
            if h0["mav_sysid"] != 1:
                fail(f"agent 0 mav_sysid={h0['mav_sysid']}, expected 1 (agent_id+1)")

        print("\n=== contract roster ===")
        if not wait_for(lambda: len(roster) > 0, 20):
            fail("no /vespa/swarm/roster published")
        else:
            with lock:
                r = roster[-1]
            ids = [a["agent_id"] for a in r["agents"]]
            if ids != list(range(N)):
                fail(f"roster agent ids {ids}, expected {list(range(N))}")
            else:
                ok(f"roster lists agents {ids}, world={r['world']}")
            if r.get("contract_version") != 1:
                fail(f"roster contract_version={r.get('contract_version')}, expected 1")

        print("\n=== command path (must ACK a rejection, not go silent) ===")
        cmd_pub = node.advertise("/vespa/agent/0/cmd", StringMsg)
        time.sleep(0.5)
        m = StringMsg()
        m.data = json.dumps({"seq": 42, "cmd": "takeoff", "alt": 5.0})
        cmd_pub.publish(m)

        if not wait_for(lambda: len(acks) > 0, 15):
            fail("command produced no ack at all; the command path is not wired")
        else:
            with lock:
                a = acks[-1]
            if a.get("seq") != 42:
                fail(f"ack seq={a.get('seq')}, expected the 42 we sent")
            if a.get("accepted") is not False:
                fail(f"ack accepted={a.get('accepted')}; with no PX4 it must be false")
            else:
                ok(f"command correctly rejected: {a.get('result')} - {a.get('detail')}")

        m2 = StringMsg()
        m2.data = json.dumps({"seq": 43, "cmd": "not_a_real_command"})
        cmd_pub.publish(m2)
        if wait_for(lambda: any(x.get("seq") == 43 for x in acks), 15):
            with lock:
                a2 = next(x for x in acks if x.get("seq") == 43)
            ok(f"unknown command acked as {a2.get('result')}")
        else:
            fail("unknown command produced no ack; it was silently dropped")

    finally:
        if bridge is not None:
            bridge.stop()
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            pass
        subprocess.run(["pkill", "-9", "-x", "gz"], capture_output=True)

    print()
    if failures:
        print(f"FAILURES: {len(failures)}")
        return 1
    print("PASS: every contract topic behaves as specified (PX4-independent surface).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
