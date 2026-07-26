#!/usr/bin/env python3
"""Verify the runtime spawn/despawn path against a live gz server.

Boots a small templated swarm, then adds and removes agents while the sim is running,
checking that namespaces stay unique and that ids are never recycled.

    python3 sim_core/scripts/test_runtime_spawn.py

Exit 0 = pass. Needs no PX4.
"""

from __future__ import annotations

import dataclasses
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vespa_sim import config as cfgmod  # noqa: E402
from vespa_sim import spawn as spawnmod  # noqa: E402
from vespa_sim import world as worldmod  # noqa: E402

BOOT_AGENTS = 4
failures: list[str] = []


def fail(msg: str) -> None:
    print(f"FAIL: {msg}", file=sys.stderr)
    failures.append(msg)


def wait_for(predicate, timeout: float, interval: float = 0.5) -> bool:
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(interval)
    return False


def main() -> int:
    if subprocess.run(["pgrep", "-x", "gz"], capture_output=True).returncode == 0:
        print("A gz process is already running; refusing to run against stale state.",
              file=sys.stderr)
        print("Stop it with: pkill -9 -x gz", file=sys.stderr)
        return 1

    cfg = dataclasses.replace(cfgmod.load(), count=BOOT_AGENTS)
    sdf = worldmod.write(cfg)
    print(f"world written: {sdf}")

    env = dict(os.environ)
    env["GZ_SIM_RESOURCE_PATH"] = worldmod.resource_path()

    proc = subprocess.Popen(
        ["gz", "sim", "-s", "-r", "-v", "2", str(sdf)],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        preexec_fn=os.setsid,
    )
    try:
        spawner = spawnmod.SwarmSpawner(world=cfg.world, model=cfg.model)

        print(f"waiting for {BOOT_AGENTS} templated agents...")
        if not wait_for(lambda: len(spawner.live_models()) >= BOOT_AGENTS, 60):
            fail(f"world never reached {BOOT_AGENTS} agents; saw {spawner.live_models()}")
            return 1
        baseline = spawner.live_models()
        print(f"  boot agents: {baseline}")

        # ---------------- runtime spawn ----------------
        new_ids = spawnmod.next_free_ids(baseline, cfg.model, 1)
        print(f"\nruntime-spawning agent id {new_ids[0]} ...")
        if new_ids[0] != BOOT_AGENTS:
            fail(f"expected next free id {BOOT_AGENTS}, got {new_ids[0]}")

        spec = cfgmod.AgentSpec(
            agent_id=new_ids[0],
            model_name=f"{cfg.model}_{new_ids[0]}",
            pose=cfgmod.Pose(x=20.0, y=0.0, z=0.2, yaw=0.0),
        )
        spawner.spawn_one(spec)

        if not wait_for(lambda: spec.model_name in spawner.live_models(), 30):
            fail(f"{spec.model_name} never appeared after runtime spawn")
        else:
            print(f"  {spec.model_name} is live")

        after_spawn = spawner.live_models()
        if len(after_spawn) != BOOT_AGENTS + 1:
            fail(f"expected {BOOT_AGENTS+1} agents after spawn, got "
                 f"{len(after_spawn)}: {after_spawn}")
        if len(set(after_spawn)) != len(after_spawn):
            fail(f"duplicate model names after runtime spawn: {after_spawn}")

        # ---------------- duplicate name must be refused ----------------
        print("\nspawning a DUPLICATE name (must be rejected, not silently renamed)...")
        try:
            spawner.spawn_one(spec)
            fail("duplicate spawn was accepted; allow_renaming=False is not in effect")
        except spawnmod.SpawnError:
            print("  correctly rejected")
        if spawner.live_models().count(spec.model_name) != 1:
            fail("duplicate spawn created a second entity")

        # ---------------- runtime despawn ----------------
        victim = f"{cfg.model}_2"
        print(f"\nruntime-removing {victim} ...")
        spawner.remove(victim)
        if not wait_for(lambda: victim not in spawner.live_models(), 30):
            fail(f"{victim} still present after removal: {spawner.live_models()}")
        else:
            print(f"  {victim} is gone")

        remaining = spawner.live_models()
        print(f"  remaining: {remaining}")
        if len(remaining) != BOOT_AGENTS:
            fail(f"expected {BOOT_AGENTS} agents after removal, got {len(remaining)}")

        # ---------------- ids must not be recycled ----------------
        print("\nchecking that the freed id is NOT recycled...")
        reused = spawnmod.next_free_ids(remaining, cfg.model, 1)[0]
        expected = BOOT_AGENTS + 1
        if reused == 2:
            fail("id 2 was recycled after despawn; the contract forbids reuse")
        elif reused != expected:
            fail(f"expected next id {expected}, got {reused}")
        else:
            print(f"  next id is {reused}, not the freed 2")

    finally:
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
    print("PASS: runtime spawn, duplicate rejection, despawn, and no id reuse all verified.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
