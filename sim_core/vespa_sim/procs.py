"""Find and stop simulator server processes.

WHY MATCHING ON THE PROCESS NAME DOES NOT WORK
----------------------------------------------
The simulator's launcher is a Ruby script, so a running server's process name is "ruby"
and only its argv says "gz sim". Name-based checks therefore match nothing at all:

    pgrep -x gz      -> no match, though the server is running
    pkill -9 -x gz   -> kills nothing

A surviving server keeps publishing the PREVIOUS world's topics, so a test that believes
it started from a clean slate silently validates leftover state. That is exactly how an
8-agent run once reported 16 agents: a 15-agent world from an earlier run was still alive.

We match on argv instead, and require argv[0:2] to be exactly ("gz", "sim"). The strictness
matters: a substring match like `pkill -f 'gz sim'` also matches the shell, editor or test
harness that merely mentions "gz sim" in its own command line, so it can kill its caller.
"""

from __future__ import annotations

import os
import signal
import subprocess
import time
from typing import List, Tuple


def sim_processes() -> List[Tuple[int, str]]:
    """Return [(pid, full command)] for every running simulator server."""
    try:
        out = subprocess.run(
            ["ps", "-eo", "pid,args", "--no-headers"],
            capture_output=True, text=True, timeout=10,
        ).stdout
    except (subprocess.SubprocessError, OSError):
        return []

    found = []
    me = os.getpid()
    for line in out.splitlines():
        parts = line.split()
        if len(parts) < 3:
            continue
        try:
            pid = int(parts[0])
        except ValueError:
            continue
        if pid == me:
            continue
        if parts[1] == "gz" and parts[2] == "sim":
            found.append((pid, " ".join(parts[1:])))
    return found


def sim_pids() -> List[int]:
    return [pid for pid, _ in sim_processes()]


def sim_kill(wait_s: float = 1.5) -> int:
    """SIGKILL every simulator server. Returns how many were signalled."""
    pids = sim_pids()
    for pid in pids:
        try:
            os.kill(pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass
    if pids:
        time.sleep(wait_s)
    return len(pids)


def assert_clean() -> None:
    """Raise if a server is already running, so tests cannot validate stale state."""
    procs = sim_processes()
    if procs:
        listing = "\n".join(f"  {pid}  {cmd}" for pid, cmd in procs)
        raise RuntimeError(
            "A simulator server is already running:\n"
            f"{listing}\n\n"
            "It is still serving its own world and topics, so this run would validate "
            "stale state rather than the world it just generated. Stop it first with:\n"
            "    python3 -c \"import sys; sys.path.insert(0,'sim_core'); "
            "from vespa_sim import procs; print(procs.sim_kill())\""
        )
