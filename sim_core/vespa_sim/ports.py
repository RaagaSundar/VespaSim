"""Per-instance PX4 port allocation.

Every formula here is transcribed from PX4 release/1.16
ROMFS/px4fmu_common/init.d-posix/px4-rc.mavlink lines 4-11, verified against the actual
clone rather than documentation. If you upgrade PX4, re-check that file.

    udp_offboard_port_local        = 14580 + i
    udp_offboard_port_remote       = 14540 + i     # clamped to 14549 when i > 9
    udp_onboard_payload_port_local = 14280 + i
    udp_onboard_payload_port_remote= 14030 + i
    udp_onboard_gimbal_port_local  = 13030 + i
    udp_onboard_gimbal_port_remote = 13280 + i
    udp_gcs_port_local             = 18570 + i

THE 14549 CLAMP
---------------
px4-rc.mavlink line 6 is:

    [ "$px4_instance" -gt 9 ] && udp_offboard_port_remote=14549

so instances 10, 11, 12 ... all *transmit* offboard telemetry to the same port, 14549.
For a swarm of 8-15 that means the conventional "connect to udpin:14540+i" approach
silently stops distinguishing agents at i=10: several autopilots talk over each other on
one socket, and a naive client attributes their telemetry to whichever agent it saw first.

The ports PX4 *binds* -- 14580+i and 18570+i -- are computed with no clamp and stay unique
for every i. So we address an agent by sending to the port it listens on rather than
listening on the port it sends to. See CommandRoute below.
"""

from __future__ import annotations

import socket
from dataclasses import dataclass
from enum import Enum
from typing import Dict, List

# Base ports, from px4-rc.mavlink.
OFFBOARD_LOCAL_BASE = 14580   # PX4 binds. Unique for all i.
OFFBOARD_REMOTE_BASE = 14540  # PX4 sends here. CLAMPED at 14549 for i > 9.
OFFBOARD_REMOTE_CLAMP = 14549
CLAMP_ABOVE_INSTANCE = 9
PAYLOAD_LOCAL_BASE = 14280
PAYLOAD_REMOTE_BASE = 14030
GIMBAL_LOCAL_BASE = 13030
GIMBAL_REMOTE_BASE = 13280
GCS_LOCAL_BASE = 18570        # PX4 binds. Unique for all i.


class CommandRoute(str, Enum):
    """How the bridge reaches a specific PX4 instance."""

    #: Send to the offboard port PX4 binds (14580+i). Unique for every i, so this is the
    #: only route that scales past 10 agents. Default.
    OFFBOARD_LOCAL = "offboard_local"

    #: Listen on the port PX4 transmits to (14540+i). Conventional and well documented,
    #: but collapses onto 14549 for i > 9 -- correct only for swarms of <= 10.
    OFFBOARD_REMOTE = "offboard_remote"

    #: Send to the GCS port PX4 binds (18570+i). Also unique for every i; useful as a
    #: fallback if OFFBOARD_LOCAL misbehaves, though it shares the link a GCS would use.
    GCS_LOCAL = "gcs_local"


@dataclass(frozen=True)
class AgentPorts:
    agent_id: int
    offboard_local: int
    offboard_remote: int
    offboard_remote_is_clamped: bool
    payload_local: int
    payload_remote: int
    gimbal_local: int
    gimbal_remote: int
    gcs_local: int

    def connection_string(self, route: CommandRoute = CommandRoute.OFFBOARD_LOCAL) -> str:
        """pymavlink connection string addressing this agent and no other."""
        if route is CommandRoute.OFFBOARD_LOCAL:
            return f"udpout:127.0.0.1:{self.offboard_local}"
        if route is CommandRoute.GCS_LOCAL:
            return f"udpout:127.0.0.1:{self.gcs_local}"
        if route is CommandRoute.OFFBOARD_REMOTE:
            return f"udpin:127.0.0.1:{self.offboard_remote}"
        raise ValueError(f"unknown route {route!r}")


def for_agent(agent_id: int) -> AgentPorts:
    if agent_id < 0:
        raise ValueError(f"agent_id must be >= 0, got {agent_id}")

    clamped = agent_id > CLAMP_ABOVE_INSTANCE
    return AgentPorts(
        agent_id=agent_id,
        offboard_local=OFFBOARD_LOCAL_BASE + agent_id,
        offboard_remote=OFFBOARD_REMOTE_CLAMP if clamped else OFFBOARD_REMOTE_BASE + agent_id,
        offboard_remote_is_clamped=clamped,
        payload_local=PAYLOAD_LOCAL_BASE + agent_id,
        payload_remote=PAYLOAD_REMOTE_BASE + agent_id,
        gimbal_local=GIMBAL_LOCAL_BASE + agent_id,
        gimbal_remote=GIMBAL_REMOTE_BASE + agent_id,
        gcs_local=GCS_LOCAL_BASE + agent_id,
    )


def for_swarm(count: int) -> List[AgentPorts]:
    return [for_agent(i) for i in range(count)]


def assert_route_is_unique(count: int, route: CommandRoute) -> None:
    """Fail loudly if `route` cannot address every agent in a swarm of `count`.

    This is the guard that stops the 14549 clamp from becoming a silent mis-attribution
    bug at i >= 10.
    """
    seen: Dict[int, int] = {}
    for p in for_swarm(count):
        port = {
            CommandRoute.OFFBOARD_LOCAL: p.offboard_local,
            CommandRoute.GCS_LOCAL: p.gcs_local,
            CommandRoute.OFFBOARD_REMOTE: p.offboard_remote,
        }[route]
        if port in seen:
            raise RuntimeError(
                f"port collision: agents {seen[port]} and {p.agent_id} both map to UDP {port} "
                f"under route '{route.value}'.\n"
                f"PX4 clamps udp_offboard_port_remote to {OFFBOARD_REMOTE_CLAMP} for instances "
                f"> {CLAMP_ABOVE_INSTANCE} (px4-rc.mavlink line 6), so '{route.value}' cannot "
                f"address a swarm of {count}. Use route '{CommandRoute.OFFBOARD_LOCAL.value}'."
            )
        seen[port] = p.agent_id


def find_conflicts(count: int, host: str = "127.0.0.1") -> List[str]:
    """Preflight: report ports already bound on the host.

    A stale PX4 from a previous run holding 14580+i is a common and confusing failure --
    the new instance appears to start but its telemetry goes to the old process.
    Only checks ports PX4 binds; the remote ports are destinations, not listeners.
    """
    problems: List[str] = []
    for p in for_swarm(count):
        for label, port in (("offboard_local", p.offboard_local), ("gcs_local", p.gcs_local)):
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                try:
                    s.bind((host, port))
                except OSError as exc:
                    problems.append(
                        f"agent {p.agent_id} {label} UDP {port} already in use ({exc.strerror}) "
                        f"-- likely a stale px4 process; run sim_core/scripts/swarm_down.py"
                    )
    return problems


def describe(count: int) -> str:
    """Human-readable port map, for logs and debugging."""
    lines = [
        f"{'agent':>5} {'sysid':>5} {'offb_local':>10} {'offb_remote':>11} {'gcs_local':>9}",
        f"{'-'*5} {'-'*5} {'-'*10} {'-'*11} {'-'*9}",
    ]
    for p in for_swarm(count):
        flag = "  <-- CLAMPED" if p.offboard_remote_is_clamped else ""
        lines.append(
            f"{p.agent_id:>5} {p.agent_id + 1:>5} {p.offboard_local:>10} "
            f"{p.offboard_remote:>11} {p.gcs_local:>9}{flag}"
        )
    return "\n".join(lines)
