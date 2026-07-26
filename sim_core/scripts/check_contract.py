#!/usr/bin/env python3
"""Validate whatever is publishing the swarm contract, mock or real.

Points at live gz-transport topics and checks them against
interface/swarm_contract.md. It does not care whether the publisher is
mock_swarm.py or the real bridge driving PX4, which is the point: the same check
validates the interface now and the finished system later.

    # schema + rates only
    python3 sim_core/scripts/check_contract.py

    # also prove per-agent addressing: command ONE agent, verify only it moves
    python3 sim_core/scripts/check_contract.py --command-test 2

The --command-test is the DONE bar in miniature. It fails if the commanded agent does
not climb, and equally if any other agent moves, which is what catches a broadcast bug
masquerading as working per-agent control.
"""

from __future__ import annotations

import argparse
import json
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gz.msgs10.battery_state_pb2 import BatteryState  # noqa: E402
from gz.msgs10.odometry_pb2 import Odometry  # noqa: E402
from gz.msgs10.stringmsg_pb2 import StringMsg  # noqa: E402
from gz.transport13 import Node  # noqa: E402

CLIMB_THRESHOLD_M = 1.0     # commanded agent must gain at least this
STATIC_TOLERANCE_M = 0.35   # every other agent must stay within this

failures: list[str] = []
warnings: list[str] = []


def fail(msg: str) -> None:
    print(f"  FAIL: {msg}")
    failures.append(msg)


def warn(msg: str) -> None:
    print(f"  WARN: {msg}")
    warnings.append(msg)


def ok(msg: str) -> None:
    print(f"  ok: {msg}")


def wait_for(pred, timeout: float, interval: float = 0.2) -> bool:
    end = time.time() + timeout
    while time.time() < end:
        if pred():
            return True
        time.sleep(interval)
    return False


class Collector:
    def __init__(self, node: Node) -> None:
        self.node = node
        self.lock = threading.Lock()
        self.roster: list[dict] = []
        self.states: dict[int, list] = {}
        self.batts: dict[int, BatteryState] = {}
        self.healths: dict[int, dict] = {}
        self.acks: list[dict] = []
        node.subscribe(StringMsg, "/vespa/swarm/roster", self._roster_cb)

    def _roster_cb(self, msg: StringMsg) -> None:
        with self.lock:
            try:
                self.roster.append(json.loads(msg.data))
            except json.JSONDecodeError as exc:
                fail(f"roster is not valid JSON: {exc}")

    def watch(self, aid: int) -> None:
        self.states.setdefault(aid, [])

        def state_cb(msg: Odometry) -> None:
            with self.lock:
                self.states[aid].append(
                    (time.time(), msg.pose.position.x, msg.pose.position.y,
                     msg.pose.position.z, msg)
                )

        def batt_cb(msg: BatteryState) -> None:
            with self.lock:
                self.batts[aid] = msg

        def health_cb(msg: StringMsg) -> None:
            with self.lock:
                try:
                    self.healths[aid] = json.loads(msg.data)
                except json.JSONDecodeError as exc:
                    fail(f"agent {aid} health is not valid JSON: {exc}")

        def ack_cb(msg: StringMsg) -> None:
            with self.lock:
                self.acks.append(json.loads(msg.data))

        self.node.subscribe(Odometry, f"/vespa/agent/{aid}/state", state_cb)
        self.node.subscribe(BatteryState, f"/vespa/agent/{aid}/battery", batt_cb)
        self.node.subscribe(StringMsg, f"/vespa/agent/{aid}/health", health_cb)
        self.node.subscribe(StringMsg, f"/vespa/agent/{aid}/cmd_ack", ack_cb)

    def z_of(self, aid: int) -> float | None:
        with self.lock:
            s = self.states.get(aid)
            return s[-1][3] if s else None

    def xyz_of(self, aid: int) -> tuple | None:
        with self.lock:
            s = self.states.get(aid)
            return (s[-1][1], s[-1][2], s[-1][3]) if s else None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--command-test", type=int, default=None, metavar="AGENT_ID",
                    help="send takeoff to this agent and verify only it moves")
    ap.add_argument("--alt", type=float, default=6.0)
    ap.add_argument("--timeout", type=float, default=45.0)
    args = ap.parse_args()

    node = Node()
    col = Collector(node)

    print("=== discovering the swarm from /vespa/swarm/roster ===")
    if not wait_for(lambda: len(col.roster) > 0, 15):
        print("  FAIL: no roster published. Is a publisher running "
              "(mock_swarm.py or run_bridge.py)?")
        return 1
    r = col.roster[-1]
    ids = [a["agent_id"] for a in r["agents"]]
    ok(f"roster: {len(ids)} agents {ids}, world='{r.get('world')}', "
       f"contract_version={r.get('contract_version')}")

    if r.get("contract_version") != 1:
        fail(f"roster contract_version={r.get('contract_version')}, expected 1")
    for a in r["agents"]:
        missing = {"agent_id", "model", "sysid", "state"} - set(a)
        if missing:
            fail(f"roster entry {a.get('agent_id')} missing {sorted(missing)}")
        if a.get("sysid") != a.get("agent_id", -99) + 1:
            fail(f"agent {a['agent_id']} sysid={a.get('sysid')}, "
                 f"contract says agent_id+1")

    for aid in ids:
        col.watch(aid)
    time.sleep(2.5)

    print("\n=== state topics ===")
    seen = [i for i in ids if col.states.get(i)]
    if len(seen) != len(ids):
        fail(f"only {len(seen)}/{len(ids)} agents publish state: missing "
             f"{sorted(set(ids) - set(seen))}")
    else:
        ok(f"all {len(ids)} agents publish /vespa/agent/<id>/state")

    positions = {i: col.xyz_of(i) for i in seen}
    rounded = {i: tuple(round(v, 2) for v in p) for i, p in positions.items() if p}
    if len(set(rounded.values())) != len(rounded):
        fail(f"agents report identical positions, so they are not independent: {rounded}")
    else:
        ok(f"every agent reports a distinct position")

    with col.lock:
        for aid in seen:
            msg = col.states[aid][-1][4]
            tags = {d.key: list(d.value) for d in msg.header.data}
            if tags.get("agent_id") != [str(aid)]:
                warn(f"agent {aid} state header has agent_id="
                     f"{tags.get('agent_id')!r}; contract 3.1 expects ['{aid}']")

    # Rate check on the 50 Hz path.
    for aid in seen[:1]:
        with col.lock:
            samples = col.states[aid]
        if len(samples) >= 10:
            span = samples[-1][0] - samples[0][0]
            hz = (len(samples) - 1) / span if span > 0 else 0
            if hz < 20:
                warn(f"state rate ~{hz:.0f} Hz on agent {aid}; contract says 50 Hz")
            else:
                ok(f"state rate ~{hz:.0f} Hz")

    print("\n=== battery topic ===")
    if not wait_for(lambda: len(col.batts) == len(ids), 8):
        fail(f"only {len(col.batts)}/{len(ids)} agents publish battery")
    else:
        with col.lock:
            pcts = {i: round(b.percentage, 1) for i, b in col.batts.items()}
        bad = {i: p for i, p in pcts.items() if not (0.0 <= p <= 100.0)}
        if bad:
            fail(f"battery percentage out of the contract's 0..100 range: {bad}")
        elif all(p <= 1.5 for p in pcts.values()):
            fail(f"every battery <= 1.5, which looks like a 0..1 scale: {pcts}")
        else:
            ok(f"battery on 0..100: {pcts}")

    print("\n=== health topic ===")
    required = {"contract_version", "agent_id", "t", "mav_sysid", "link", "px4_alive",
                "armed", "mode", "position_valid", "ekf_ok", "failsafe", "battery_pct"}
    if not wait_for(lambda: len(col.healths) == len(ids), 8):
        fail(f"only {len(col.healths)}/{len(ids)} agents publish health")
    else:
        with col.lock:
            h = col.healths[ids[0]]
        missing = required - set(h)
        if missing:
            fail(f"health missing contract fields: {sorted(missing)}")
        else:
            ok(f"health has all contract fields "
               f"(agent {ids[0]}: link={h['link']}, mode={h['mode']})")

    # ------------------------------------------------------------------ command test
    if args.command_test is not None:
        target = args.command_test
        print(f"\n=== command test: takeoff agent {target} to {args.alt} m ===")
        if target not in seen:
            fail(f"agent {target} is not in the roster {ids}")
            return 1 if failures else 0

        before = {i: col.xyz_of(i) for i in seen}
        z0 = before[target][2]
        print(f"  baseline z of agent {target}: {z0:.2f}")

        pub = node.advertise(f"/vespa/agent/{target}/cmd", StringMsg)
        time.sleep(0.7)
        m = StringMsg()
        m.data = json.dumps({"seq": 9001, "cmd": "takeoff", "alt": args.alt})
        pub.publish(m)
        print(f"  sent: {m.data}")

        if not wait_for(lambda: any(a.get("seq") == 9001 for a in col.acks), 10):
            fail("no cmd_ack for the takeoff; the command path is not wired")
        else:
            with col.lock:
                a = next(x for x in col.acks if x.get("seq") == 9001)
            if a.get("accepted"):
                ok(f"command accepted: {a.get('result')}")
            else:
                fail(f"command rejected: {a.get('result')} - {a.get('detail')}")

        print(f"  watching for climb (up to {args.timeout:g}s)...")
        climbed = wait_for(
            lambda: (col.z_of(target) or z0) - z0 >= CLIMB_THRESHOLD_M, args.timeout
        )
        z1 = col.z_of(target)
        if climbed:
            ok(f"agent {target} climbed {z1 - z0:.2f} m (z {z0:.2f} -> {z1:.2f})")
        else:
            fail(f"agent {target} did not climb: z {z0:.2f} -> {z1:.2f} "
                 f"(needed +{CLIMB_THRESHOLD_M} m)")

        # The other half of the test, and the one that actually proves addressing.
        moved = []
        for i in seen:
            if i == target:
                continue
            b, a_ = before[i], col.xyz_of(i)
            if b and a_:
                d = max(abs(a_[0] - b[0]), abs(a_[1] - b[1]), abs(a_[2] - b[2]))
                if d > STATIC_TOLERANCE_M:
                    moved.append((i, round(d, 2)))
        if moved:
            fail(f"agents that should NOT have moved did: {moved}. "
                 f"The command is reaching more than its target agent.")
        else:
            ok(f"all {len(seen)-1} other agents stayed put "
               f"(within {STATIC_TOLERANCE_M} m)")

    print()
    if failures:
        print(f"CONTRACT CHECK FAILED: {len(failures)} failure(s), "
              f"{len(warnings)} warning(s)")
        return 1
    print(f"CONTRACT CHECK PASSED ({len(warnings)} warning(s))")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
