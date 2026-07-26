# VespaSim Swarm Contract

**Status: DRAFT — NOT YET AGREED.**
**contract_version: 1**

This file is the *only* interface between the simulation core (`feature/sim-core`) and the
coordination/visualization layer (`feature/swarm-layer`). Neither side should read the other's code.

> ⚠️ **This draft was written by the sim-core track because no contract file existed.**
> It must be reconciled with the swarm-layer engineer before either side depends on it.
> The specific decision to weigh is in [§8 Wire format rationale](#8-wire-format-rationale).

---

## 1. Transport

All topics are on the simulator's native transport (`gz-transport13`), not ROS 2.

ROS 2 is **not** installed in the current dev environment, so no ROS 2 bridge is defined in v1.
If the swarm-layer needs ROS 2, see [§9](#9-optional-ros-2-bridge-not-in-v1) — it is an additive change
that does not alter the transport contract.

Consumers need no custom protobuf build. Everything is either a stock `gz.msgs` type or a
UTF-8 JSON string inside `gz.msgs.StringMsg`.

---

## 2. Agent identity and namespacing

| Concept | Value | Example (agent 3) |
|---|---|---|
| Agent id | 0-based integer, contiguous `0..N-1` at boot | `3` |
| Topic namespace | `/vespa/agent/{id}` | `/vespa/agent/3` |
| Simulator model name | `{model_type}_{id}` | `vespa_x500_3` |
| MAVLink system id | `id + 1` (PX4 sets `MAV_SYS_ID = instance+1`) | `4` |
| PX4 instance index | `id` | `3` |

Agent id, PX4 instance index, and the model-name suffix are **always the same integer**. A consumer
can rely on this. Ids are *not* reused within a single sim run once an agent is despawned
(see [§6](#6-lifecycle-and-discovery)).

---

## 3. State topics (sim-core publishes)

### 3.1 `/vespa/agent/{id}/state` — `gz.msgs.Odometry` @ 50 Hz

Position, orientation, and velocity. Emitted by the stock `OdometryPublisher` system configured with
`<dimensions>3</dimensions>`.

| Field | Meaning | Units / frame |
|---|---|---|
| `header.stamp` | sim time | sec + nsec since sim start |
| `pose.position.{x,y,z}` | position in the **simulator world frame (ENU)** | metres |
| `pose.orientation.{w,x,y,z}` | body→world rotation | unit quaternion |
| `twist.linear.{x,y,z}` | linear velocity, **BODY frame** | m/s |
| `twist.angular.{x,y,z}` | angular rate, **BODY frame** | rad/s |
| `header.data["frame_id"]` | `vespa_world` | string |
| `header.data["child_frame_id"]` | `vespa_x500_{id}/base_link` | string |
| `header.data["agent_id"]` | `"{id}"` | string |

**Frame notes that matter:**
- Position is **absolute world pose**, ENU (x=East, y=North, z=Up). It is *not* relative to the agent's
  spawn point, despite gz's default `odom_frame` naming. `<odom_frame>` is set explicitly to `vespa_world`.
- Twist is in the **body frame** (the simulator rotates it into body on publish), not the world frame. If the
  swarm-layer wants world-frame velocity it must rotate by `pose.orientation`.
- ENU, **not** PX4's internal NED. Sim-core does the conversion; the swarm-layer never sees NED.
- Velocity is derived kinematically as a 10-sample rolling mean, so it lags a true derivative slightly.

### 3.2 `/vespa/agent/{id}/battery` — `gz.msgs.BatteryState` @ 1 Hz

Battery **proxy** — a `LinearBatteryPlugin` discharge model, not a physical cell model.

| Field | Meaning | Units |
|---|---|---|
| `voltage` | terminal voltage | V |
| `current` | instantaneous draw | A |
| `charge` | remaining charge | Ah |
| `capacity` | full capacity | Ah |
| `percentage` | state of charge, **0–100** | % |
| `power_supply_status` | `CHARGING` / `DISCHARGING` / `FULL` / `NOT_CHARGING` | enum |

`percentage` is 0–100 (the plugin is configured with `<fix_issue_225>true</fix_issue_225>`; without it
the engine reports 0–1 and drains 100× too fast). Discharge starts at t=0 and does not auto-stop.

### 3.3 `/vespa/agent/{id}/health` — `gz.msgs.StringMsg` (JSON) @ 1 Hz

The autopilot-side truth that the simulator cannot know. Sourced from MAVLink.

```json
{
  "contract_version": 1,
  "agent_id": 3,
  "t": 1721980000.123,
  "mav_sysid": 4,
  "link": true,
  "px4_alive": true,
  "armed": false,
  "mode": "AUTO.LOITER",
  "position_valid": true,
  "ekf_ok": true,
  "failsafe": false,
  "battery_pct": 87.4
}
```

| Field | Type | Meaning |
|---|---|---|
| `link` | bool | MAVLink heartbeat seen within the last 3 s |
| `px4_alive` | bool | the PX4 process for this agent is running |
| `armed` | bool | motors armed |
| `mode` | string | PX4 flight mode, e.g. `AUTO.LOITER`, `AUTO.TAKEOFF`, `OFFBOARD` |
| `position_valid` | bool | local position estimate valid — **required before arming** |
| `ekf_ok` | bool | EKF reports healthy |
| `failsafe` | bool | vehicle is in a failsafe condition |

`link: false` or `px4_alive: false` means the agent is **not commandable**; the swarm-layer should
treat its `state` topic as stale even if the simulator keeps publishing pose (the model still exists in physics).

---

## 4. Command topic (sim-core subscribes)

### `/vespa/agent/{id}/cmd` — `gz.msgs.StringMsg` (JSON)

One JSON object per message. Publishing to agent `id` affects **only** that agent.

```json
{"seq": 7, "cmd": "takeoff", "alt": 5.0}
```

| Field | Required | Meaning |
|---|---|---|
| `cmd` | yes | command name, see table below |
| `seq` | no | client-chosen id echoed in the ack; use it to correlate |

| `cmd` | Extra fields | Effect |
|---|---|---|
| `arm` | — | arm motors |
| `disarm` | — | disarm motors |
| `takeoff` | `alt` (m, default `MIS_TAKEOFF_ALT` = 2.5) | arm if needed, then take off to `alt` AGL |
| `land` | — | land at current position |
| `hold` | — | switch to `AUTO.LOITER` — hold current position |
| `goto_local` | `x`,`y`,`z` (m, ENU world), optional `yaw` (rad) | fly to a world-frame point |

Unknown `cmd` values are rejected with an ack, never silently ignored.

### `/vespa/agent/{id}/cmd_ack` — `gz.msgs.StringMsg` (JSON)

```json
{"contract_version": 1, "agent_id": 3, "seq": 7, "cmd": "takeoff",
 "accepted": true, "result": "ACCEPTED", "detail": ""}
```

`accepted` reflects whether the autopilot **accepted** the command, not whether the manoeuvre finished.
`result` mirrors the MAVLink `COMMAND_ACK` result name (`ACCEPTED`, `DENIED`, `TEMPORARILY_REJECTED`,
`FAILED`, `UNSUPPORTED`), or `REJECTED_BY_BRIDGE` for malformed input / unknown agent / no link.

Watch the `state` topic to observe the actual manoeuvre.

---

## 5. Swarm roster (sim-core publishes)

### `/vespa/swarm/roster` — `gz.msgs.StringMsg` (JSON) @ 1 Hz

How a consumer discovers which agents exist, including agents added or removed at runtime.

```json
{
  "contract_version": 1,
  "t": 1721980000.123,
  "world": "vespa_swarm",
  "model_type": "vespa_x500",
  "agents": [
    {"agent_id": 0, "model": "vespa_x500_0", "sysid": 1, "state": "ready"},
    {"agent_id": 1, "model": "vespa_x500_1", "sysid": 2, "state": "ready"},
    {"agent_id": 3, "model": "vespa_x500_3", "sysid": 4, "state": "spawning"}
  ]
}
```

`state` ∈ `spawning` | `ready` | `unhealthy` | `despawning` | `gone`.

The roster is authoritative. Agent ids are **not contiguous** after a runtime despawn (the example above
has no agent 2). Consumers must iterate the roster, not `range(N)`.

---

## 6. Lifecycle and discovery

1. **Boot.** Sim-core reads its config, generates the world, starts the sim server, then starts one PX4
   instance per agent. The roster appears as soon as the bridge is up; agents transition
   `spawning → ready` as each autopilot's heartbeat and position estimate come good.
2. **Runtime add.** A new agent appears in the roster as `spawning`, then `ready`. Its topics exist only
   from that point. New ids continue upward from the highest ever used; **ids are never recycled**.
3. **Runtime remove.** The agent goes `despawning → gone`, is published once as `gone`, then dropped from
   the roster. Its topics stop. Consumers must tolerate a topic disappearing.
4. **Readiness.** Do not send commands to an agent until it is `ready` in the roster **and** its health
   shows `link: true, position_valid: true`. Commands sent earlier will be rejected — PX4 cannot arm
   without a valid local position estimate.

---

## 7. Rates, QoS, versioning

- The transport is best-effort pub/sub. There is **no** replay, durability, or delivery guarantee.
  A late subscriber sees nothing until the next publish — hence the 1 Hz roster/health heartbeats.
- `state` @ 50 Hz is the only high-rate topic. At 15 agents that is ~750 msg/s.
- `contract_version` is an integer on every JSON payload. Additive field changes keep the version;
  any removal or semantic change increments it. Consumers should ignore unknown JSON fields.

---

## 8. Wire format rationale

**This is the decision to reconcile.** Three options were considered:

| Option | Cost |
|---|---|
| **Chosen: stock `gz.msgs` for state + JSON-in-`StringMsg` for control/health** | Mixed representation. |
| Custom `.proto` for everything | Cleanest single schema, but forces the swarm-layer to build a message-generator project and manage `GZ_DESCRIPTOR_PATH` just to read a topic. Real integration risk for two parallel tracks. |
| JSON for everything | Uniform and simple, but wastes the stock engine plugins that already emit `Odometry`/`BatteryState` for free, and adds parse cost to the 50 Hz path. |

**Recommendation: keep the chosen split.** The high-rate path stays efficient binary protobuf produced by
stock engine plugins with no custom code; the low-rate control path stays human-readable, inspectable with
`vespasim topic -e`, and extensible without a rebuild on either side.

**If the swarm-layer engineer prefers a single custom `.proto`, say so now** — it is cheap to change before
either side is written, and expensive afterwards.

---

## 9. Optional ROS 2 bridge (not in v1)

If ROS 2 is added later, `ros_gz_bridge` maps the above 1:1 with no change to the sim topics:

| sim topic | ROS 2 topic | ROS 2 type |
|---|---|---|
| `/vespa/agent/{id}/state` | `/vespa/agent/{id}/state` | `nav_msgs/msg/Odometry` |
| `/vespa/agent/{id}/battery` | `/vespa/agent/{id}/battery` | `sensor_msgs/msg/BatteryState` |
| `/vespa/agent/{id}/health` | `/vespa/agent/{id}/health` | `std_msgs/msg/String` |
| `/vespa/agent/{id}/cmd` | `/vespa/agent/{id}/cmd` | `std_msgs/msg/String` |

The ROS 2 namespace mirrors the simulator namespace exactly, so per-agent isolation is preserved.

---

## 10. Quick reference

```
sim-core PUBLISHES:
  /vespa/agent/{id}/state     gz.msgs.Odometry      50 Hz
  /vespa/agent/{id}/battery   gz.msgs.BatteryState   1 Hz
  /vespa/agent/{id}/health    gz.msgs.StringMsg      1 Hz   JSON
  /vespa/agent/{id}/cmd_ack   gz.msgs.StringMsg      event  JSON
  /vespa/swarm/roster         gz.msgs.StringMsg      1 Hz   JSON

sim-core SUBSCRIBES:
  /vespa/agent/{id}/cmd       gz.msgs.StringMsg      event  JSON
```
