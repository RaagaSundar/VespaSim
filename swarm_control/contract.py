"""Python binding for ``interface/swarm_contract.md`` v1.

This module is the *only* place in the swarm layer that knows the wire format. Everything
else — behaviors, comms modeling, dashboard — depends on these dataclasses. When the contract
changes, the blast radius is this file plus ``testing/mock_plant.py``.

Field names and units here are normative and mirror the contract document exactly. Serialization
is JSON-shaped dicts; the transport decides how those dicts actually travel.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from enum import Enum
from typing import Any

# --- schema identifiers -------------------------------------------------------------------

SCHEMA_AGENT_STATE = "vespa.agent_state.v1"
SCHEMA_AGENT_CMD = "vespa.agent_cmd.v1"
SCHEMA_ROSTER = "vespa.roster.v1"
SCHEMA_CLOCK = "vespa.clock.v1"

FRAME = "enu_local"
NS_PER_S = 1_000_000_000

# --- topics -------------------------------------------------------------------------------

TOPIC_ROSTER = "/swarm/roster"
TOPIC_CLOCK = "/swarm/clock"
TOPIC_STATE_WILDCARD = "/swarm/agent/+/state"
TOPIC_CMD_WILDCARD = "/swarm/agent/+/cmd"


def topic_state(agent_id: str) -> str:
    return f"/swarm/agent/{agent_id}/state"


def topic_cmd(agent_id: str) -> str:
    return f"/swarm/agent/{agent_id}/cmd"


def agent_id_from_topic(topic: str) -> str:
    """Extract ``uav_03`` from ``/swarm/agent/uav_03/state``."""
    parts = topic.split("/")
    if len(parts) != 5 or parts[1] != "swarm" or parts[2] != "agent":
        raise ContractError(f"not an agent topic: {topic!r}")
    return parts[3]


class ContractError(ValueError):
    """Raised when a message does not conform to the contract."""


# --- enums --------------------------------------------------------------------------------


class AgentMode(str, Enum):
    IDLE = "IDLE"
    ARMED = "ARMED"
    TAKEOFF = "TAKEOFF"
    FLYING = "FLYING"
    RTL = "RTL"
    LANDING = "LANDING"
    LANDED = "LANDED"
    FAILSAFE = "FAILSAFE"


class CommandType(str, Enum):
    VELOCITY = "VELOCITY"
    POSITION = "POSITION"
    HOLD = "HOLD"


class YawMode(str, Enum):
    HEADING = "HEADING"
    HOLD = "HOLD"


# --- vector -------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Vec3:
    """A 3-vector in ``enu_local``: +x East, +y North, +z Up. Metres or metres/second."""

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0

    def __add__(self, o: "Vec3") -> "Vec3":
        return Vec3(self.x + o.x, self.y + o.y, self.z + o.z)

    def __sub__(self, o: "Vec3") -> "Vec3":
        return Vec3(self.x - o.x, self.y - o.y, self.z - o.z)

    def __mul__(self, k: float) -> "Vec3":
        return Vec3(self.x * k, self.y * k, self.z * k)

    __rmul__ = __mul__

    def __truediv__(self, k: float) -> "Vec3":
        return Vec3(self.x / k, self.y / k, self.z / k)

    def norm(self) -> float:
        return math.sqrt(self.x * self.x + self.y * self.y + self.z * self.z)

    def norm_xy(self) -> float:
        """Horizontal magnitude. Most swarm geometry is a top-down problem."""
        return math.hypot(self.x, self.y)

    def normalized(self) -> "Vec3":
        n = self.norm()
        return Vec3() if n < 1e-9 else self / n

    def clamped(self, limit: float) -> "Vec3":
        """Scale down to ``limit`` if longer, preserving direction."""
        n = self.norm()
        return self if n <= limit or n < 1e-9 else self * (limit / n)

    def with_z(self, z: float) -> "Vec3":
        return Vec3(self.x, self.y, z)

    def heading(self) -> float:
        """Yaw in radians, CCW from East, from the horizontal components."""
        return math.atan2(self.y, self.x)

    def as_dict(self) -> dict[str, float]:
        return {"x": self.x, "y": self.y, "z": self.z}

    @staticmethod
    def from_dict(d: Any, *, field_name: str) -> "Vec3":
        if not isinstance(d, dict):
            raise ContractError(f"{field_name}: expected object, got {type(d).__name__}")
        try:
            return Vec3(float(d["x"]), float(d["y"]), float(d["z"]))
        except (KeyError, TypeError, ValueError) as exc:
            raise ContractError(f"{field_name}: malformed vector {d!r}") from exc


ZERO = Vec3()


def distance(a: Vec3, b: Vec3) -> float:
    return (a - b).norm()


def distance_xy(a: Vec3, b: Vec3) -> float:
    return (a - b).norm_xy()


def wrap_angle(a: float) -> float:
    """Wrap to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


# --- messages -----------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Health:
    battery_pct: float = 100.0
    gps_fix: bool = True

    def as_dict(self) -> dict[str, Any]:
        return {"battery_pct": self.battery_pct, "gps_fix": self.gps_fix}

    @staticmethod
    def from_dict(d: Any) -> "Health":
        if d is None:
            return Health()
        if not isinstance(d, dict):
            raise ContractError("health: expected object")
        return Health(
            battery_pct=float(d.get("battery_pct", 100.0)),
            gps_fix=bool(d.get("gps_fix", True)),
        )


@dataclass(frozen=True, slots=True)
class AgentState:
    """Published by the sim core on ``/swarm/agent/{id}/state``.

    ``valid=False`` means the sim core knows the pose is untrustworthy (mid-respawn, physics
    reset). Consumers must treat it as a dropped message, not as data.
    """

    agent_id: str
    stamp_ns: int
    position: Vec3
    velocity: Vec3
    heading_rad: float
    mode: AgentMode = AgentMode.FLYING
    health: Health = Health()
    valid: bool = True
    frame: str = FRAME

    @property
    def stamp_s(self) -> float:
        return self.stamp_ns / NS_PER_S

    def as_dict(self) -> dict[str, Any]:
        return {
            "schema": SCHEMA_AGENT_STATE,
            "agent_id": self.agent_id,
            "stamp_ns": self.stamp_ns,
            "frame": self.frame,
            "position": self.position.as_dict(),
            "velocity": self.velocity.as_dict(),
            "heading_rad": self.heading_rad,
            "mode": self.mode.value,
            "health": self.health.as_dict(),
            "valid": self.valid,
        }

    @staticmethod
    def from_dict(d: dict[str, Any]) -> "AgentState":
        _require_schema(d, SCHEMA_AGENT_STATE)
        _require_frame(d)
        try:
            return AgentState(
                agent_id=str(d["agent_id"]),
                stamp_ns=int(d["stamp_ns"]),
                position=Vec3.from_dict(d["position"], field_name="position"),
                velocity=Vec3.from_dict(d["velocity"], field_name="velocity"),
                heading_rad=float(d["heading_rad"]),
                mode=AgentMode(d.get("mode", AgentMode.FLYING.value)),
                health=Health.from_dict(d.get("health")),
                valid=bool(d.get("valid", True)),
                frame=str(d.get("frame", FRAME)),
            )
        except KeyError as exc:
            raise ContractError(f"AgentState missing required field {exc.args[0]!r}") from exc
        except ValueError as exc:
            raise ContractError(f"AgentState: {exc}") from exc


@dataclass(frozen=True, slots=True)
class AgentCommand:
    """Published by the swarm layer on ``/swarm/agent/{id}/cmd``.

    ``VELOCITY`` is the primary type. ``HOLD`` means *decelerate to a stationary hover and stay
    there* — it is what the comms-denial safety fallback emits, and the sim core must honour it
    even if no further commands arrive.
    """

    agent_id: str
    stamp_ns: int
    type: CommandType = CommandType.VELOCITY
    velocity: Vec3 | None = None
    position: Vec3 | None = None
    yaw_rad: float = 0.0
    yaw_mode: YawMode = YawMode.HEADING
    frame: str = FRAME

    def __post_init__(self) -> None:
        if self.type is CommandType.VELOCITY and self.velocity is None:
            raise ContractError("VELOCITY command requires a velocity")
        if self.type is CommandType.POSITION and self.position is None:
            raise ContractError("POSITION command requires a position")

    @staticmethod
    def hold(agent_id: str, stamp_ns: int, yaw_rad: float = 0.0) -> "AgentCommand":
        """Stationary hover. Used by the comms fallback ladder's terminal state."""
        return AgentCommand(
            agent_id=agent_id,
            stamp_ns=stamp_ns,
            type=CommandType.HOLD,
            velocity=ZERO,
            yaw_rad=yaw_rad,
            yaw_mode=YawMode.HOLD,
        )

    @staticmethod
    def velocity_cmd(
        agent_id: str, stamp_ns: int, velocity: Vec3, yaw_rad: float | None = None
    ) -> "AgentCommand":
        return AgentCommand(
            agent_id=agent_id,
            stamp_ns=stamp_ns,
            type=CommandType.VELOCITY,
            velocity=velocity,
            yaw_rad=velocity.heading() if yaw_rad is None else yaw_rad,
            yaw_mode=YawMode.HEADING,
        )

    def as_dict(self) -> dict[str, Any]:
        return {
            "schema": SCHEMA_AGENT_CMD,
            "agent_id": self.agent_id,
            "stamp_ns": self.stamp_ns,
            "frame": self.frame,
            "type": self.type.value,
            "velocity": self.velocity.as_dict() if self.velocity else None,
            "position": self.position.as_dict() if self.position else None,
            "yaw_rad": self.yaw_rad,
            "yaw_mode": self.yaw_mode.value,
        }

    @staticmethod
    def from_dict(d: dict[str, Any]) -> "AgentCommand":
        _require_schema(d, SCHEMA_AGENT_CMD)
        _require_frame(d)
        try:
            vel = d.get("velocity")
            pos = d.get("position")
            return AgentCommand(
                agent_id=str(d["agent_id"]),
                stamp_ns=int(d["stamp_ns"]),
                type=CommandType(d.get("type", CommandType.VELOCITY.value)),
                velocity=Vec3.from_dict(vel, field_name="velocity") if vel else None,
                position=Vec3.from_dict(pos, field_name="position") if pos else None,
                yaw_rad=float(d.get("yaw_rad", 0.0)),
                yaw_mode=YawMode(d.get("yaw_mode", YawMode.HEADING.value)),
                frame=str(d.get("frame", FRAME)),
            )
        except KeyError as exc:
            raise ContractError(f"AgentCommand missing required field {exc.args[0]!r}") from exc
        except ValueError as exc:
            raise ContractError(f"AgentCommand: {exc}") from exc


@dataclass(frozen=True, slots=True)
class RosterEntry:
    agent_id: str
    spawned: bool = True


@dataclass(frozen=True, slots=True)
class Roster:
    """Authoritative list of which agents exist. The swarm layer will not command an id
    that is absent from the roster."""

    stamp_ns: int
    agents: tuple[RosterEntry, ...] = ()
    datum: dict[str, float] | None = None

    def spawned_ids(self) -> list[str]:
        return [a.agent_id for a in self.agents if a.spawned]

    def as_dict(self) -> dict[str, Any]:
        return {
            "schema": SCHEMA_ROSTER,
            "stamp_ns": self.stamp_ns,
            "datum": self.datum,
            "agents": [{"agent_id": a.agent_id, "spawned": a.spawned} for a in self.agents],
        }

    @staticmethod
    def from_dict(d: dict[str, Any]) -> "Roster":
        _require_schema(d, SCHEMA_ROSTER)
        entries = tuple(
            RosterEntry(agent_id=str(a["agent_id"]), spawned=bool(a.get("spawned", True)))
            for a in d.get("agents", [])
        )
        return Roster(stamp_ns=int(d["stamp_ns"]), agents=entries, datum=d.get("datum"))


@dataclass(frozen=True, slots=True)
class Clock:
    stamp_ns: int
    paused: bool = False

    def as_dict(self) -> dict[str, Any]:
        return {"schema": SCHEMA_CLOCK, "stamp_ns": self.stamp_ns, "paused": self.paused}

    @staticmethod
    def from_dict(d: dict[str, Any]) -> "Clock":
        _require_schema(d, SCHEMA_CLOCK)
        return Clock(stamp_ns=int(d["stamp_ns"]), paused=bool(d.get("paused", False)))


# --- validation helpers -------------------------------------------------------------------


def _require_schema(d: Any, expected: str) -> None:
    if not isinstance(d, dict):
        raise ContractError(f"expected a message object, got {type(d).__name__}")
    got = d.get("schema")
    if got != expected:
        # Reject unknown versions loudly rather than best-effort parsing (contract §Versioning).
        raise ContractError(f"schema mismatch: expected {expected!r}, got {got!r}")


def _require_frame(d: dict[str, Any]) -> None:
    frame = d.get("frame", FRAME)
    if frame != FRAME:
        raise ContractError(f"unsupported frame {frame!r}; swarm layer only handles {FRAME!r}")


__all__ = [
    "SCHEMA_AGENT_STATE", "SCHEMA_AGENT_CMD", "SCHEMA_ROSTER", "SCHEMA_CLOCK",
    "FRAME", "NS_PER_S", "TOPIC_ROSTER", "TOPIC_CLOCK",
    "TOPIC_STATE_WILDCARD", "TOPIC_CMD_WILDCARD",
    "topic_state", "topic_cmd", "agent_id_from_topic",
    "ContractError", "AgentMode", "CommandType", "YawMode",
    "Vec3", "ZERO", "distance", "distance_xy", "wrap_angle",
    "Health", "AgentState", "AgentCommand", "Roster", "RosterEntry", "Clock",
    "replace",
]
