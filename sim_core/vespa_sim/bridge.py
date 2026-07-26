"""The contract bridge: gz-transport <-> PX4 MAVLink.

Publishes each agent's state, battery, health and command acks on the topics defined in
interface/swarm_contract.md, and applies commands from that agent's command topic to that
agent's autopilot.

One process serves the whole swarm. At 15 agents that is ~750 state msgs/s, which Python
handles comfortably; running 15 separate bridge processes would cost far more in context
switching and make supervision harder.

DEGRADED MODE
-------------
If PX4 is not running, the gz half still works: state and battery republish normally and
health reports link=false, px4_alive=false. Commands are rejected with an explicit ack
rather than silently dropped. This is what lets the state path be developed and tested
before the autopilot layer exists.

FRAMES
------
The contract publishes world-frame ENU. PX4's local frame is NED with its origin at the
point where that agent's EKF initialised, which is its spawn position, not the gz world
origin. Any command carrying a world-frame position is therefore converted as:

    relative_enu = target_world_enu - spawn_enu
    ned = (relative_enu.y, relative_enu.x, -relative_enu.z)

so the spawn pose must be known for goto_local to be correct.
"""

from __future__ import annotations

import json
import math
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional

from gz.msgs10.battery_state_pb2 import BatteryState
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.transport13 import Node

from .config import AgentSpec
from .ports import CommandRoute, for_agent

CONTRACT_VERSION = 1

HEARTBEAT_TIMEOUT_S = 3.0
ROSTER_PERIOD_S = 1.0
BATTERY_REPUBLISH_PERIOD_S = 1.0

# PX4 custom mode encoding (PX4_CUSTOM_MAIN_MODE_*, PX4_CUSTOM_SUB_MODE_AUTO_*).
PX4_MAIN_MODE_AUTO = 4
PX4_SUB_MODE_AUTO_LOITER = 3
PX4_SUB_MODE_AUTO_TAKEOFF = 2
PX4_SUB_MODE_AUTO_LAND = 6

try:
    from pymavlink import mavutil
    HAVE_PYMAVLINK = True
except ImportError:  # pragma: no cover
    mavutil = None
    HAVE_PYMAVLINK = False


class AgentState:
    SPAWNING = "spawning"
    READY = "ready"
    UNHEALTHY = "unhealthy"
    DESPAWNING = "despawning"
    GONE = "gone"


@dataclass
class AgentLink:
    """MAVLink connection to one PX4 instance.

    Addressed via the port PX4 *binds* (14580+i) rather than the one it transmits to
    (14540+i), because the latter is clamped to 14549 for instances > 9 and stops being
    unique. See ports.py.
    """

    spec: AgentSpec
    route: CommandRoute = CommandRoute.OFFBOARD_LOCAL

    conn: object | None = field(default=None, init=False)
    last_heartbeat: float = field(default=0.0, init=False)
    armed: bool = field(default=False, init=False)
    mode: str = field(default="UNKNOWN", init=False)
    position_valid: bool = field(default=False, init=False)
    ekf_ok: bool = field(default=False, init=False)
    failsafe: bool = field(default=False, init=False)
    _lock: threading.Lock = field(default_factory=threading.Lock, init=False)
    _stop: threading.Event = field(default_factory=threading.Event, init=False)
    _thread: Optional[threading.Thread] = field(default=None, init=False)

    # -- offboard setpoint streaming (only active during a goto_local) --
    _setpoint_ned: Optional[tuple] = field(default=None, init=False)

    @property
    def connection_string(self) -> str:
        return for_agent(self.spec.agent_id).connection_string(self.route)

    @property
    def linked(self) -> bool:
        return (time.time() - self.last_heartbeat) < HEARTBEAT_TIMEOUT_S

    def start(self) -> None:
        if not HAVE_PYMAVLINK:
            return
        self._thread = threading.Thread(
            target=self._run, name=f"mav-{self.spec.agent_id}", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)

    def _connect(self) -> None:
        self.conn = mavutil.mavlink_connection(
            self.connection_string,
            source_system=245,          # a GCS-ish sysid, distinct from any vehicle (i+1)
            source_component=190,
        )

    def _run(self) -> None:
        """RX loop: track health, and keep offboard setpoints flowing when commanded."""
        backoff = 1.0
        while not self._stop.is_set():
            try:
                if self.conn is None:
                    self._connect()

                # udpout is send-first: PX4 only learns our address once we transmit.
                self._send_heartbeat()

                msg = self.conn.recv_match(blocking=True, timeout=0.5)
                if msg is not None:
                    self._ingest(msg)

                # Offboard requires setpoints at >2 Hz or PX4 drops out of the mode.
                if self._setpoint_ned is not None:
                    self._send_setpoint(*self._setpoint_ned)

                backoff = 1.0
            except Exception:
                # A dead socket must not take down the bridge for the other agents.
                self.conn = None
                self._stop.wait(backoff)
                backoff = min(backoff * 2, 10.0)

    def _send_heartbeat(self) -> None:
        now = time.time()
        if now - getattr(self, "_last_hb_tx", 0.0) < 1.0:
            return
        self._last_hb_tx = now
        self.conn.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0,
        )

    def _ingest(self, msg) -> None:
        t = msg.get_type()
        with self._lock:
            if t == "HEARTBEAT":
                # Ignore anything that is not the vehicle we are addressing.
                if msg.get_srcSystem() != self.spec.sysid:
                    return
                self.last_heartbeat = time.time()
                self.armed = bool(
                    msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                )
                self.mode = self._decode_mode(msg)
            elif t == "SYS_STATUS":
                sensors = msg.onboard_control_sensors_health
                self.ekf_ok = bool(sensors & mavutil.mavlink.MAV_SYS_STATUS_AHRS)
            elif t == "EXTENDED_SYS_STATE":
                pass
            elif t == "LOCAL_POSITION_NED":
                self.position_valid = True
            elif t == "GPS_RAW_INT":
                if msg.fix_type >= 3:
                    self.position_valid = True
            elif t == "STATUSTEXT":
                if b"failsafe" in bytes(msg.text, "utf-8", "ignore").lower():
                    self.failsafe = True

    @staticmethod
    def _decode_mode(hb) -> str:
        try:
            mapping = mavutil.mode_mapping_bynumber(hb.type)
            if mapping and hb.custom_mode in mapping:
                return mapping[hb.custom_mode]
        except Exception:
            pass
        main = (hb.custom_mode >> 16) & 0xFF
        sub = (hb.custom_mode >> 24) & 0xFF
        names = {
            1: "MANUAL", 2: "ALTCTL", 3: "POSCTL", 4: "AUTO",
            5: "ACRO", 6: "OFFBOARD", 7: "STABILIZED",
        }
        base = names.get(main, f"MODE{main}")
        if main == PX4_MAIN_MODE_AUTO:
            subs = {1: "READY", 2: "TAKEOFF", 3: "LOITER", 4: "MISSION",
                    5: "RTL", 6: "LAND", 7: "RTGS", 8: "FOLLOW", 9: "PRECLAND"}
            return f"AUTO.{subs.get(sub, sub)}"
        return base

    # ------------------------------------------------------------------ commands

    def _command_long(self, command: int, *params: float) -> None:
        p = list(params) + [0.0] * (7 - len(params))
        self.conn.mav.command_long_send(
            self.spec.sysid, 1, command, 0, *p[:7]
        )

    def _send_setpoint(self, n: float, e: float, d: float, yaw: float) -> None:
        # type_mask: use position only, ignore velocity/accel/yaw_rate.
        self.conn.mav.set_position_target_local_ned_send(
            int(time.time() * 1000) & 0xFFFFFFFF,
            self.spec.sysid, 1,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b0000101111111000,
            n, e, d, 0, 0, 0, 0, 0, 0, yaw, 0,
        )

    def apply(self, cmd: dict) -> tuple[bool, str, str]:
        """Apply one contract command. Returns (accepted, result, detail)."""
        if not HAVE_PYMAVLINK:
            return False, "REJECTED_BY_BRIDGE", "pymavlink is not installed"
        if not self.linked or self.conn is None:
            return False, "REJECTED_BY_BRIDGE", (
                f"no MAVLink heartbeat from agent {self.spec.agent_id} "
                f"on {self.connection_string}"
            )

        name = str(cmd.get("cmd", "")).lower()
        try:
            if name == "arm":
                self._command_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            elif name == "disarm":
                self._command_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)
            elif name == "takeoff":
                if not self.position_valid:
                    return False, "TEMPORARILY_REJECTED", (
                        "no valid position estimate yet; PX4 cannot arm"
                    )
                alt = float(cmd.get("alt", 2.5))
                self._setpoint_ned = None
                self._command_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
                time.sleep(0.3)
                self._command_long(
                    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                    0, 0, 0, float("nan"), float("nan"), float("nan"), alt,
                )
            elif name == "land":
                self._setpoint_ned = None
                self._command_long(mavutil.mavlink.MAV_CMD_NAV_LAND)
            elif name == "hold":
                self._setpoint_ned = None
                self._command_long(
                    mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                    PX4_MAIN_MODE_AUTO, PX4_SUB_MODE_AUTO_LOITER,
                )
            elif name == "goto_local":
                n, e, d = self._world_enu_to_local_ned(
                    float(cmd["x"]), float(cmd["y"]), float(cmd["z"])
                )
                yaw = float(cmd.get("yaw", 0.0))
                self._setpoint_ned = (n, e, d, yaw)
                self._send_setpoint(n, e, d, yaw)
                time.sleep(0.2)  # PX4 needs a setpoint stream before OFFBOARD is accepted
                self._command_long(
                    mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 6, 0,
                )
            else:
                return False, "UNSUPPORTED", f"unknown command {name!r}"
        except KeyError as exc:
            return False, "REJECTED_BY_BRIDGE", f"missing field {exc}"
        except Exception as exc:  # noqa: BLE001
            return False, "FAILED", f"{type(exc).__name__}: {exc}"

        return True, "ACCEPTED", ""

    def _world_enu_to_local_ned(self, x: float, y: float, z: float) -> tuple:
        sp = self.spec.pose
        rx, ry, rz = x - sp.x, y - sp.y, z - sp.z
        return ry, rx, -rz  # ENU -> NED

    def health(self) -> dict:
        with self._lock:
            linked = self.linked
            return {
                "contract_version": CONTRACT_VERSION,
                "agent_id": self.spec.agent_id,
                "t": round(time.time(), 3),
                "mav_sysid": self.spec.sysid,
                "link": linked,
                "px4_alive": linked,
                "armed": self.armed if linked else False,
                "mode": self.mode if linked else "UNKNOWN",
                "position_valid": self.position_valid if linked else False,
                "ekf_ok": self.ekf_ok if linked else False,
                "failsafe": self.failsafe if linked else False,
            }


class Bridge:
    def __init__(self, world: str, model: str, specs: List[AgentSpec],
                 route: CommandRoute = CommandRoute.OFFBOARD_LOCAL) -> None:
        self.world = world
        self.model = model
        self.specs = {s.agent_id: s for s in specs}
        self.node = Node()
        self.links: Dict[int, AgentLink] = {}
        self._state_pubs: Dict[int, object] = {}
        self._batt_pubs: Dict[int, object] = {}
        self._ack_pubs: Dict[int, object] = {}
        self._last_batt: Dict[int, float] = {}
        self._battery_pct: Dict[int, float] = {}
        self._stop = threading.Event()
        self._route = route
        self._roster_pub = self.node.advertise("/vespa/swarm/roster", StringMsg)
        self._health_pubs: Dict[int, object] = {}

    # ------------------------------------------------------------------ wiring

    def start(self) -> None:
        for aid, spec in self.specs.items():
            self._wire_agent(aid, spec)
        threading.Thread(target=self._roster_loop, name="roster", daemon=True).start()

    def _wire_agent(self, aid: int, spec: AgentSpec) -> None:
        ns = spec.ns
        self._state_pubs[aid] = self.node.advertise(f"{ns}/state", Odometry)
        self._batt_pubs[aid] = self.node.advertise(f"{ns}/battery", BatteryState)
        self._health_pubs[aid] = self.node.advertise(f"{ns}/health", StringMsg)
        self._ack_pubs[aid] = self.node.advertise(f"{ns}/cmd_ack", StringMsg)

        src_odom = f"/model/{spec.model_name}/odometry"
        src_batt = f"/model/{spec.model_name}/battery/vespa_pack/state"

        self.node.subscribe(Odometry, src_odom, self._make_odom_cb(aid))
        self.node.subscribe(BatteryState, src_batt, self._make_batt_cb(aid))
        self.node.subscribe(StringMsg, f"{ns}/cmd", self._make_cmd_cb(aid))

        link = AgentLink(spec=spec, route=self._route)
        self.links[aid] = link
        link.start()

    # ------------------------------------------------------------------ callbacks

    def _make_odom_cb(self, aid: int):
        pub = self._state_pubs[aid]

        def cb(msg: Odometry) -> None:
            out = Odometry()
            out.CopyFrom(msg)
            # Stamp identity so a consumer holding a single message can attribute it.
            entry = out.header.data.add()
            entry.key = "agent_id"
            entry.value.append(str(aid))
            pub.publish(out)

        return cb

    def _make_batt_cb(self, aid: int):
        pub = self._batt_pubs[aid]

        def cb(msg: BatteryState) -> None:
            self._battery_pct[aid] = msg.percentage
            # gz emits at 50 Hz; the contract specifies 1 Hz. Throttle rather than
            # flooding every consumer with data that changes imperceptibly.
            now = time.time()
            if now - self._last_batt.get(aid, 0.0) < BATTERY_REPUBLISH_PERIOD_S:
                return
            self._last_batt[aid] = now
            out = BatteryState()
            out.CopyFrom(msg)
            pub.publish(out)

        return cb

    def _make_cmd_cb(self, aid: int):
        ack_pub = self._ack_pubs[aid]

        def cb(msg: StringMsg) -> None:
            seq = None
            name = ""
            try:
                cmd = json.loads(msg.data)
                if not isinstance(cmd, dict):
                    raise ValueError("payload is not a JSON object")
                seq = cmd.get("seq")
                name = str(cmd.get("cmd", ""))
                accepted, result, detail = self.links[aid].apply(cmd)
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
            ack_pub.publish(ack)

        return cb

    # ------------------------------------------------------------------ roster

    def _agent_state(self, aid: int) -> str:
        link = self.links.get(aid)
        if link is None:
            return AgentState.GONE
        if link.linked:
            return AgentState.READY if link.position_valid else AgentState.SPAWNING
        return AgentState.UNHEALTHY

    def _roster_loop(self) -> None:
        while not self._stop.is_set():
            agents = []
            for aid in sorted(self.specs):
                spec = self.specs[aid]
                agents.append({
                    "agent_id": aid,
                    "model": spec.model_name,
                    "sysid": spec.sysid,
                    "state": self._agent_state(aid),
                })

                health = self.links[aid].health()
                pct = self._battery_pct.get(aid)
                health["battery_pct"] = round(pct, 2) if pct is not None else None
                hm = StringMsg()
                hm.data = json.dumps(health)
                self._health_pubs[aid].publish(hm)

            msg = StringMsg()
            msg.data = json.dumps({
                "contract_version": CONTRACT_VERSION,
                "t": round(time.time(), 3),
                "world": self.world,
                "model_type": self.model,
                "agents": agents,
            })
            self._roster_pub.publish(msg)
            self._stop.wait(ROSTER_PERIOD_S)

    def stop(self) -> None:
        self._stop.set()
        for link in self.links.values():
            link.stop()
