"""Contract-conformant stand-in for the sim core. **Disposable.**

This exists only so the swarm layer can be run and demonstrated before ``feature/sim-core``
lands. It lives inside ``swarm_control/`` because it is swarm-layer test scaffolding — it is
*not* an implementation of the sim core and must be deleted once the real one exists.

What it deliberately does model, because the swarm layer's correctness depends on it:

- First-order velocity tracking with an acceleration limit, so commanded and actual velocity
  differ. A controller tuned against instantly-obeyed setpoints falls apart on real dynamics.
- The **500 ms command timeout** from contract §5.1: absent commands decelerate to hover rather
  than coasting forever. If the swarm layer ever relies on coasting, it breaks here first.
- Per-agent heterogeneity, so agents do not move in unnatural lockstep.

What it does not model, and must not: radio comms of any kind. Under assumption A5 the sim core
knows nothing about links or jamming — that is entirely the swarm layer's concern. Adding comms
here would hide bugs in the real separation of concerns.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field

from ..contract import (
    NS_PER_S,
    AgentCommand,
    AgentMode,
    AgentState,
    Clock,
    CommandType,
    ContractError,
    Health,
    Roster,
    RosterEntry,
    Vec3,
    YawMode,
    agent_id_from_topic,
    topic_state,
    wrap_angle,
    TOPIC_CLOCK,
    TOPIC_CMD_WILDCARD,
    TOPIC_ROSTER,
)
from ..transport import Transport

COMMAND_TIMEOUT_S = 0.5  # contract §5.1


@dataclass
class PlantParams:
    max_speed_mps: float = 14.0
    max_accel_mps2: float = 6.0
    max_yaw_rate_radps: float = 2.5
    position_gain: float = 1.2  # only used for POSITION-type commands
    heterogeneity: float = 0.06  # ±6% per-agent variation in responsiveness
    battery_drain_pct_per_s: float = 0.03


@dataclass
class _Vehicle:
    agent_id: str
    position: Vec3
    velocity: Vec3 = Vec3()
    heading_rad: float = 0.0
    battery_pct: float = 100.0
    accel_scale: float = 1.0
    last_cmd: AgentCommand | None = None
    last_cmd_age_s: float = math.inf


class MockPlant:
    """Steppable fake swarm. The caller owns the clock, which keeps runs deterministic."""

    def __init__(
        self,
        transport: Transport,
        agent_ids: list[str],
        initial_positions: list[Vec3],
        params: PlantParams | None = None,
        *,
        seed: int = 0,
        datum: dict[str, float] | None = None,
    ) -> None:
        if len(agent_ids) != len(initial_positions):
            raise ValueError("agent_ids and initial_positions must be the same length")
        self.transport = transport
        self.params = params or PlantParams()
        self.datum = datum
        self._rng = random.Random(seed)
        self._stamp_ns = 0
        self.vehicles: dict[str, _Vehicle] = {}
        for aid, pos in zip(agent_ids, initial_positions):
            jitter = 1.0 + self._rng.uniform(-self.params.heterogeneity, self.params.heterogeneity)
            self.vehicles[aid] = _Vehicle(agent_id=aid, position=pos, accel_scale=jitter)
        self.rejected_commands = 0

    def attach(self) -> None:
        """Subscribe to command topics. Call once, after the transport is started."""
        self.transport.subscribe(TOPIC_CMD_WILDCARD, self._on_command)

    # --- command intake ---------------------------------------------------------------

    def _on_command(self, topic: str, payload: dict) -> None:
        try:
            cmd = AgentCommand.from_dict(payload)
        except ContractError:
            # A real sim core would drop malformed commands on the floor; so do we, but we
            # count them so tests can assert the swarm layer never emits garbage.
            self.rejected_commands += 1
            return
        aid = agent_id_from_topic(topic)
        if aid != cmd.agent_id:
            self.rejected_commands += 1
            return
        veh = self.vehicles.get(aid)
        if veh is None:
            self.rejected_commands += 1
            return
        veh.last_cmd = cmd
        veh.last_cmd_age_s = 0.0

    # --- integration ------------------------------------------------------------------

    async def step(self, dt_s: float) -> None:
        self._stamp_ns += int(dt_s * NS_PER_S)
        p = self.params
        for veh in self.vehicles.values():
            veh.last_cmd_age_s += dt_s
            target = self._target_velocity(veh)

            # First-order tracking with an acceleration limit.
            dv = (target - veh.velocity).clamped(p.max_accel_mps2 * veh.accel_scale * dt_s)
            veh.velocity = (veh.velocity + dv).clamped(p.max_speed_mps)
            veh.position = veh.position + veh.velocity * dt_s

            veh.heading_rad = self._slew_heading(veh, dt_s)
            veh.battery_pct = max(0.0, veh.battery_pct - p.battery_drain_pct_per_s * dt_s)

        await self._publish(dt_s)

    def _target_velocity(self, veh: _Vehicle) -> Vec3:
        cmd = veh.last_cmd
        # Contract §5.1: stale commands decelerate to hover, they do not coast.
        if cmd is None or veh.last_cmd_age_s > COMMAND_TIMEOUT_S:
            return Vec3()
        if cmd.type is CommandType.HOLD:
            return Vec3()
        if cmd.type is CommandType.POSITION and cmd.position is not None:
            err = cmd.position - veh.position
            return (err * self.params.position_gain).clamped(self.params.max_speed_mps)
        return (cmd.velocity or Vec3()).clamped(self.params.max_speed_mps)

    def _slew_heading(self, veh: _Vehicle, dt_s: float) -> float:
        cmd = veh.last_cmd
        if cmd is None or veh.last_cmd_age_s > COMMAND_TIMEOUT_S:
            return veh.heading_rad
        if cmd.yaw_mode is YawMode.HOLD:
            return veh.heading_rad
        err = wrap_angle(cmd.yaw_rad - veh.heading_rad)
        limit = self.params.max_yaw_rate_radps * dt_s
        return wrap_angle(veh.heading_rad + max(-limit, min(limit, err)))

    # --- publication ------------------------------------------------------------------

    async def _publish(self, dt_s: float) -> None:
        for veh in self.vehicles.values():
            state = AgentState(
                agent_id=veh.agent_id,
                stamp_ns=self._stamp_ns,
                position=veh.position,
                velocity=veh.velocity,
                heading_rad=veh.heading_rad,
                mode=AgentMode.FLYING,
                health=Health(battery_pct=veh.battery_pct, gps_fix=True),
                valid=True,
            )
            await self.transport.publish(topic_state(veh.agent_id), state.as_dict())
        await self.transport.publish(TOPIC_CLOCK, Clock(stamp_ns=self._stamp_ns).as_dict())

    async def publish_roster(self) -> None:
        roster = Roster(
            stamp_ns=self._stamp_ns,
            agents=tuple(RosterEntry(agent_id=a, spawned=True) for a in self.vehicles),
            datum=self.datum,
        )
        await self.transport.publish(TOPIC_ROSTER, roster.as_dict())

    @property
    def stamp_ns(self) -> int:
        return self._stamp_ns
