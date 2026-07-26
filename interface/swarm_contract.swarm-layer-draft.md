# VespaSim Swarm Contract

**Status:** RFC — draft, not yet ratified
**Version:** `v1` (schema strings are versioned; see [Versioning](#versioning))
**Owners:** `feature/sim-core` (producer of state, consumer of commands) · `feature/swarm-layer` (consumer of state, producer of commands)

This file is the *only* interface between the two tracks. Neither side may reach across it. The
sim-core track owns everything below the contract (Gazebo spawning, SITL, flight dynamics,
sensors); the swarm-layer track owns everything above it (coordination, mission logic, comms
modeling, dashboard).

If you need something that isn't in here, change this file first and tell the other track — do not
work around it.

---

## 1. Transport neutrality

The contract defines **topic names, message schemas, units, frames, and rates**. It deliberately
does **not** mandate a transport. Any transport that can carry named topics of JSON-serializable
records satisfies it: ROS 2 topics, Gazebo Transport, MQTT, or an in-process bus.

Rationale: ROS 2 is not currently installed in this environment, and the swarm layer must be
runnable and demonstrable before the sim core exists. The swarm layer therefore addresses topics
through an adapter and depends only on the schemas below.

**If the sim-core track picks ROS 2**, map each schema to a `.msg` with field names and units
unchanged, and record the chosen mapping in §7. Field names in this document are normative; the
serialization is not.

---

## 2. Coordinate frames and units

| Concept | Definition |
|---|---|
| Frame id | `enu_local` |
| Axes | **ENU** — `+x` East, `+y` North, `+z` Up |
| Origin | The **mission datum**, a single fixed point shared by all agents for the whole run |
| Position | meters |
| Velocity | meters/second, expressed in `enu_local` (**world frame, not body frame**) |
| Angles | radians, yaw measured CCW from `+x` (East), range `[-π, π]` |
| Time | integer nanoseconds, **simulation clock**, monotonic |

> **Open question (O1):** if the sim core is MAVLink/SITL-native it may prefer WGS84 lat/lon/alt.
> The swarm layer works in a local metric tangent plane and will not carry geodetic math.
> If geodetic is unavoidable, the **sim core** performs the conversion and still publishes
> `enu_local` on these topics. Confirm before either track builds.

---

## 3. Topics

| Topic | Direction | Publisher | Rate |
|---|---|---|---|
| `/swarm/roster` | sim-core → swarm-layer | sim core | on change + ≥0.2 Hz keepalive |
| `/swarm/agent/{agent_id}/state` | sim-core → swarm-layer | sim core | **≥10 Hz** (20–50 Hz preferred) |
| `/swarm/agent/{agent_id}/cmd` | swarm-layer → sim-core | swarm layer | ≤50 Hz |
| `/swarm/clock` | sim-core → swarm-layer | sim core | ≥1 Hz |

`{agent_id}` is substituted literally, e.g. `/swarm/agent/uav_03/state`.

Topics **not** in this table are private to one track. In particular, the swarm layer's internal
comms/link/belief topics are not part of this contract and the sim core must not consume them.

---

## 4. Messages

### 4.1 `AgentState` — `/swarm/agent/{id}/state`

Published by the sim core, one message per agent per tick.

```jsonc
{
  "schema": "vespa.agent_state.v1",
  "agent_id": "uav_03",         // string, stable for the whole run
  "stamp_ns": 1690000000000000, // int, sim clock, monotonic
  "frame": "enu_local",
  "position": { "x": 12.5, "y": -4.0, "z": 30.0 },   // m
  "velocity": { "x": 1.2,  "y": 0.0,  "z": 0.0 },    // m/s, world frame
  "heading_rad": 0.7853,        // yaw, CCW from East
  "mode": "FLYING",             // see AgentMode
  "health": {
    "battery_pct": 87.5,        // 0..100
    "gps_fix": true
  },
  "valid": true                 // false => ignore the kinematics in this message
}
```

**`AgentMode`** — `IDLE` · `ARMED` · `TAKEOFF` · `FLYING` · `RTL` · `LANDING` · `LANDED` · `FAILSAFE`

The swarm layer only commands agents in `FLYING`. It will not attempt to arm or take off; that is
mission-start choreography owned by the sim core (see O3).

`valid: false` means the sim core knows the pose is untrustworthy (mid-respawn, physics reset,
diverged solver). The swarm layer treats it exactly like a dropped message — it does **not** feed
it into neighbor beliefs.

### 4.2 `AgentCommand` — `/swarm/agent/{id}/cmd`

Published by the swarm layer.

```jsonc
{
  "schema": "vespa.agent_cmd.v1",
  "agent_id": "uav_03",
  "stamp_ns": 1690000000000000,
  "frame": "enu_local",
  "type": "VELOCITY",            // VELOCITY | POSITION | HOLD
  "velocity": { "x": 2.0, "y": 1.0, "z": 0.0 },  // m/s — required iff type==VELOCITY
  "position": null,                               // required iff type==POSITION
  "yaw_rad": 0.4636,             // desired heading
  "yaw_mode": "HEADING"          // HEADING (track yaw_rad) | HOLD (keep current)
}
```

**`VELOCITY` is the primary command type.** It is what both coordination behaviors naturally emit
and it degrades gracefully — a stale velocity setpoint is survivable, a stale position setpoint
snaps agents backward.

`POSITION` exists as a fallback: if SITL can only accept position targets in the chosen flight
mode, the swarm layer will integrate its own setpoints and emit `POSITION` instead. Sim core
should implement at least one and declare which in §7.

`HOLD` means *decelerate to a stationary hover at current position and hold*. It is emitted by the
comms-denial safety fallback and must be honored even if no further commands arrive.

### 4.3 `Roster` — `/swarm/roster`

```jsonc
{
  "schema": "vespa.roster.v1",
  "stamp_ns": 1690000000000000,
  "datum": { "lat": 37.4133, "lon": -121.9958, "alt_m": 12.0 }, // origin of enu_local
  "agents": [
    { "agent_id": "uav_00", "spawned": true },
    { "agent_id": "uav_01", "spawned": true }
  ]
}
```

The roster is authoritative for **which agents exist**. The swarm layer will not command an
`agent_id` absent from the roster. `datum` is informational — it lets the dashboard label a map —
and is not used for control math.

### 4.4 `Clock` — `/swarm/clock`

```jsonc
{ "schema": "vespa.clock.v1", "stamp_ns": 1690000000000000, "paused": false }
```

Lets the swarm layer detect a paused or time-scaled sim without inferring it from state gaps.

---

## 5. Command safety semantics

These are the rules the sim core must implement for the swarm layer's failure handling to mean
anything.

1. **Command timeout.** If no `AgentCommand` arrives for an agent within **500 ms**, the sim core
   must decelerate that agent to hover — *not* continue the last velocity indefinitely.
   The swarm layer relies on this as a backstop; it does not replace the swarm layer's own
   `HOLD` command, which is issued deliberately and much earlier.
2. **No command extrapolation.** The sim core must not predict or extend swarm-layer intent.
3. **Rate limiting is the sim core's job.** The swarm layer emits saturated but otherwise raw
   setpoints; acceleration and jerk limits belong to the vehicle model.
4. **Rejection is silent-safe.** If a command is unsatisfiable (geofence, mode), the sim core
   holds and reflects the resulting state in `AgentState.mode`. There is no negative-ack topic.

---

## 6. Assumptions this contract encodes

Each is a place the two tracks can silently diverge. **Sim-core track: please confirm or reject
each explicitly.**

| # | Assumption | Impact if wrong |
|---|---|---|
| **A1** | State is published at ≥10 Hz with monotonic sim-time stamps. | The swarm layer's staleness and dead-reckoning logic is timed in sim seconds; wall-clock stamps under a time-scaled sim would make comms degradation fire at the wrong moments. |
| **A2** | Frame is a shared local ENU tangent plane in meters, common origin. | See O1. Geodetic input would require conversion the swarm layer does not do. |
| **A3** | Agents accept world-frame velocity setpoints (GUIDED/OFFBOARD-style); sim core owns attitude and low-level control. | If only position targets are possible, swarm layer switches to `POSITION`; behavior tuning changes but the schema does not. |
| **A4** | `agent_id`s are stable strings, known at mission start, and the spawned count matches the mission file's `swarm.size`. | Mid-run identity changes would invalidate per-agent belief history. |
| **A5** | **The sim core does not model radio comms at all.** Range, link topology, and jamming are entirely swarm-layer concepts. | ← **Highest-risk assumption.** If the sim core also plans to model RF, we build it twice and they will disagree. If the sim core *wants* to own RF, this contract needs a link-state topic and the swarm layer consumes it instead of computing it. |
| **A6** | No inter-agent collision guarantee from the sim core. | Separation is a swarm-layer responsibility; assumed, not delegated. |
| **A7** | Commanded z-velocity is honored — the sim core does not independently hold altitude against swarm-layer setpoints. | Fighting altitude controllers produce a visibly bouncing swarm. |
| **A8** | Agents are already armed and airborne in `FLYING` before the swarm layer is expected to command them. | See O3. |

### Open questions

- **O1** — Geodetic vs local ENU. Who converts? (§2)
- **O2** — Does the sim core want to own RF/comms modeling instead of the swarm layer? (A5)
- **O3** — Who runs takeoff choreography: sim core at spawn, or swarm layer via a mission phase?
  Currently assumed sim core.
- **O4** — `VELOCITY` or `POSITION` — which will SITL actually accept in the chosen flight mode? (§4.2)
- **O5** — Is there a geofence, and does the swarm layer need to know its bounds to avoid
  commanding into it?

---

## 7. Implementation register

Filled in by each track as it lands. Empty means not yet implemented.

| Item | sim-core | swarm-layer |
|---|---|---|
| Transport | _TBD_ | pluggable adapter; in-process bus today, ROS 2 backend to follow |
| Command type implemented | _TBD_ (O4) | `VELOCITY` primary, `POSITION` + `HOLD` supported |
| Serialization | _TBD_ | JSON |
| Clock source | _TBD_ | consumes `/swarm/clock`, falls back to `stamp_ns` |

---

## Versioning

Every message carries a `schema` string ending in a version (`vespa.agent_state.v1`). Receivers
must reject unknown major versions loudly rather than best-effort parsing. Additive optional
fields do not bump the version; renames, unit changes, and removals do.

---

## Changelog

- **v1 (draft)** — initial RFC authored by the swarm-layer track. Unreviewed by sim-core.
