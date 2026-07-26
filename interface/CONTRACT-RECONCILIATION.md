# Contract reconciliation — sim-core ⇄ swarm-layer

**Status: OPEN. Both tracks must agree before integration.**

Both engineers independently wrote `interface/swarm_contract.md`, each noting that no contract
file existed. Neither is wrong; they were written in parallel and they disagree.

- `interface/swarm_contract.md` — sim-core's version. Keeps the canonical path: it is already
  merged to `main` and it is backed by working code (`sim_core/vespa_sim/bridge.py`).
- `interface/swarm_contract.swarm-layer-draft.md` — swarm-layer's version. Preserved unchanged
  so nothing is lost.

Neither has been clobbered and no winner has been picked unilaterally. This file lists the
actual deltas and what each costs, so the decision is a five-minute conversation instead of an
archaeology exercise.

**Good news first:** the sim-core draft *confirms* the swarm-layer's single riskiest assumption.

---

## 1. Resolved by sim-core's draft — no action

| swarm-layer assumption | Outcome |
|---|---|
| **A5** — sim core models no radio comms at all | ✅ **Confirmed.** Nothing in the sim-core contract mentions RF, link state, or jamming. Comms denial stays entirely swarm-layer. No duplicated work. |
| **O1** — local ENU vs geodetic | ✅ **Resolved: ENU world frame, metres.** Sim-core converts from PX4 NED internally; the swarm layer never sees NED. Exactly what was wanted. |
| **A6** — no inter-agent collision guarantee | ✅ Holds. Separation remains swarm-layer's job. |
| **A1** — state at ≥10 Hz with sim-time stamps | ✅ Exceeded: 50 Hz `gz.msgs.Odometry` with sim-time `header.stamp`. |

---

## 2. Must be reconciled — ranked by cost of getting it wrong

### 2.1 🔴 Velocity reference frame — silent corruption risk

| | |
|---|---|
| **sim-core** | `twist.linear` is **BODY frame** (gz rotates it on publish) |
| **swarm-layer** | assumes **world ENU** velocity throughout |

This is the most dangerous item on the list because nothing fails loudly. Flocking's alignment
term averages neighbour velocities, and the belief store dead-reckons `p + v·t` — both silently
produce garbage if `v` is body-frame, and the symptom is "the flock behaves a bit oddly", not a
crash.

**Recommendation:** sim-core keeps publishing body-frame twist (it is the gz default and cheap),
and the swarm layer rotates by `pose.orientation` at the contract boundary in `contract.py`.
Whichever way it goes, **write it in the contract in bold** — this is a one-line fix and a
multi-day debugging session in equal measure.

### 2.2 🔴 Command model — streaming velocity vs discrete verbs

| | |
|---|---|
| **sim-core** | `arm` · `disarm` · `takeoff` · `land` · `hold` · `goto_local{x,y,z,yaw}` |
| **swarm-layer** | streams `VELOCITY` setpoints at 20 Hz; `POSITION` and `HOLD` also defined |

The swarm layer's whole coordination output is a desired *velocity* vector per agent per tick.
There is currently no way to express that. `goto_local` is a position target, and streaming
position targets at 20 Hz through the command/ack path is not what that path was built for.

**This is the swarm-layer's open question O4, and sim-core answered "position only".**

**Recommendation — cheapest path by a wide margin:** sim-core already runs an offboard setpoint
streamer; `bridge.py:221` sets a position-only `type_mask` with the comment *"use position only,
ignore velocity/accel/yaw_rate."* Adding a `set_velocity{vx,vy,vz,yaw_rate}` command that flips
that mask to velocity reuses the existing loop. Estimated: small.

The alternative — swarm layer integrates its own velocity into position setpoints — is possible
(the contract already defines a `POSITION` type for exactly this) but it fights the autopilot,
loses the smoothness velocity control gives, and puts a 20 Hz load on a JSON command path.

### 2.3 🟠 Takeoff choreography — swarm-layer assumption A8 is wrong

The swarm-layer draft assumed agents are already armed and airborne in `FLYING` before it is
asked to command them (open question O3). Sim-core's lifecycle (§6) is the opposite: nothing
arms until a consumer sends `arm` / `takeoff`, and commands are rejected until the roster says
`ready` **and** health shows `link: true, position_valid: true`.

**Action:** swarm-layer must add a mission start-up phase — poll the roster, wait for readiness,
issue `arm` + `takeoff`, and only then begin coordination. Nothing in the coordination or comms
logic changes; this is a new phase in `runner.py`. **Assumption A8 is withdrawn.**

### 2.4 🟠 Agent identity

| | |
|---|---|
| **sim-core** | 0-based **integer**, non-contiguous after runtime despawn, never recycled |
| **swarm-layer** | stable **string** `uav_03`, contiguous, count fixed at mission start |

Two real consequences for the swarm layer:

- `behaviors/formation.py:_slot_index_of` recovers a formation slot by parsing the numeric
  suffix of `uav_03`. With integer ids this gets simpler, not harder.
- **Non-contiguous ids break the assumption that slot index == agent id.** Formation slot
  assignment must become an explicit ordered mapping over the roster, not `range(N)`. Sim-core's
  §5 warns about this directly: *"Consumers must iterate the roster, not range(N)."*
  **Assumption A4 is withdrawn.**

### 2.5 🟡 Topic namespace and wire format

| | sim-core | swarm-layer |
|---|---|---|
| Namespace | `/vespa/agent/{id}/…` | `/swarm/agent/{id}/…` |
| Transport | gz-transport 13 | transport-neutral |
| State | `gz.msgs.Odometry` (protobuf) | JSON `vespa.agent_state.v1` |
| Health / battery | separate topics | embedded in `AgentState.health` |
| Versioning | `contract_version: 1` (int) | `schema: "…v1"` (string) |

**Recommendation:** adopt sim-core's namespace, transport, and wire format wholesale. It is
backed by working code and by stock Gazebo plugins; the swarm layer's is not load-bearing.

The swarm layer was explicitly built for this: nothing in `behaviors/`, `comms.py`, `belief.py`
or `degradation.py` imports a transport or touches the wire format. The blast radius is
`swarm_control/contract.py` plus a new gz-transport backend in `swarm_control/transport/`
(where `ros2.py` currently sits as a documented stub). **This is the change the adapter layer
was designed to absorb.**

Sim-core's §8 asks whether the swarm layer would prefer a single custom `.proto`.
**Answer: no.** Keep the split. Stock `gz.msgs` on the 50 Hz path and JSON on the control path
is the right trade, and forcing a protobuf toolchain on the consumer for no gain is exactly the
integration risk that section identifies.

### 2.6 🟡 Command timeout — a safety rule with no counterpart

The swarm-layer draft (§5.1) requires: *if no command arrives within 500 ms, decelerate to
hover.* Sim-core has no equivalent rule; `goto_local` latches until superseded.

This matters specifically for comms denial. The `SAFE_HOVER` rung emits a `HOLD` on the
assumption that a latched setpoint will not keep flying an agent into a jammer. Sim-core's
`hold` command covers the deliberate case, so the ladder still works — but the *backstop* for a
crashed or wedged swarm-layer process does not exist.

**Recommendation:** add the timeout to sim-core, or explicitly record that there is no backstop
and that the swarm layer is solely responsible for liveness.

---

## 3. Not a contract issue — scale mismatch worth flagging

Sim-core is configured for **8 × PX4 x500 quadcopters at 4 m spacing**. The swarm-layer demo
missions assume fixed-wing-ish scale: 14 m slot spacing, 120 m comms range, 560 m patrol legs,
11 m/s cruise.

Nothing structural — mission YAML is all tunable — but the shipped missions will need rescaling
for the real vehicles, and comms ranges want re-picking so denial zones remain meaningful at
4 m spacing. Worth doing together once §2 is settled.

---

## 4. Suggested order

1. Agree §2.1 (velocity frame) and §2.2 (command model) — these gate everything else.
2. Sim-core adds `set_velocity`; swarm-layer adds the start-up arm/takeoff phase.
3. Swarm-layer rewrites `contract.py` to sim-core's schema and adds a gz-transport backend.
4. Merge the two contract documents into one at `interface/swarm_contract.md`, delete the draft
   and this file.
5. Joint end-to-end run: real Gazebo + PX4 SITL underneath, swarm layer and dashboard on top.

Until step 3, the swarm layer runs against `swarm_control/testing/mock_plant.py`, which conforms
to the swarm-layer draft. That stand-in is disposable and should be deleted at step 5.
