# Swarm layer

Coordination, mission scripting, and visualization for VespaSim. Talks to the sim core **only**
through the topics and schemas in [`interface/swarm_contract.md`](../interface/swarm_contract.md).
It knows nothing about Gazebo, SITL, or how agents are simulated.

## Running

```bash
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python fastapi uvicorn websockets pyyaml numpy pytest

# live dashboard on http://127.0.0.1:8000
.venv/bin/python -m swarm_control.runner missions/patrol_jammer.yaml --dashboard

# headless, prints comms-state tallies
.venv/bin/python -m swarm_control.runner missions/patrol_jammer.yaml --duration 120 --fast

.venv/bin/python -m pytest swarm_control/tests -q
```

`missions/patrol_jammer.yaml` is the demo: a nine-ship wedge whose outbound leg transits a hard
jammer and whose return leg clips a partial one. Watch the tally in the top right go
`NOMINAL → LOST_LINK → DEGRADED → NOMINAL` at around t=18s, t=36s and t=42s.

> **The sim core does not exist yet.** `swarm_control/testing/mock_plant.py` is a
> contract-conformant stand-in so this layer can be run and demonstrated today. It is
> **disposable** — delete it once `feature/sim-core` lands.

## Structure

| Path | Role |
|---|---|
| `contract.py` | The only file that knows the wire format. Contract changes land here. |
| `transport/` | `Transport` ABC + in-process bus. `ros2.py` is a documented stub. |
| `comms.py` | Link graph: effective range, symmetry, transit blocking. |
| `belief.py` | Per-agent beliefs, dead reckoning, the two confidence decays. |
| `view.py` | **The information boundary.** What one agent knows. |
| `behaviors/` | Formation (line/wedge/grid) and flocking. Read views, nothing else. |
| `degradation.py` | The comms-denial fallback ladder. |
| `controller.py` | Per-tick pipeline; owns truth, never hands it to a behaviour. |
| `mission.py` | YAML scenario parsing and validation. |

## The design decision that matters

**Behaviours never see global truth.** A controller that computes every agent's command from a
complete world snapshot makes comms denial cosmetic — you can jam whatever you like and the maths
does not change. Instead the controller builds one `AgentView` per agent per tick containing only
what that agent could actually have received given the current link graph, and behaviours accept
nothing else. `test_behaviors_cannot_reach_beyond_the_view` guards this.

The other half is the split between what needs a radio and what does not:

- **Pre-briefed** (survives total comms loss): route, search area, formation shape, own slot
  index, cruise speed and altitude.
- **Onboard** (survives): the agent's own state — GPS/IMU are not peer links.
- **Needs comms** (degrades): neighbour states, and the virtual leader's *current* pose.

A jammed agent still knows where the mission was going. It just no longer knows where the
formation *is*.

## The ladder

| Rung | Trigger | Action |
|---|---|---|
| `NOMINAL` | leader heard | behaviour output passes through |
| `DEGRADED` | anchor stale, or reconstructed second-hand from a neighbour | reduced correction authority, speed capped at cruise |
| `LOST_LINK` | no anchor at all | continue on the **briefed track**; if nothing is briefed, hold **last known heading**, decaying |
| `SAFE_HOVER` | blind past timeout **and** nothing briefed to fly | `HOLD` command — flyaway prevention |

Recovery is hysteretic: regaining contact requires `recover_hold_s` of *continuous* contact before
returning to `NOMINAL`, climbing back through `DEGRADED`.

### Things that are subtle, and were bugs first

- **Links are symmetric.** A jammed agent's link is dead at *both* ends. The one-sided version
  looks right and silently halves the effect of jamming.
- **The leader can itself be jammed.** Its beacon originates at the lead ship, so when *it* enters
  a zone the whole formation loses the anchor on the same tick. This is intentional.
- **Re-anchoring needs provenance.** Two agents that have both lost the leader will otherwise
  reconstruct it from each other, agree perfectly, and hold a phantom — a stable consensus with
  nothing real underneath. Re-anchoring is only allowed from a strictly better-informed neighbour.
- **Separation trusts stale beliefs longer than cohesion does.** Being wrong about where a
  neighbour is matters more for not hitting it than for grouping with it.
- **Parking in a jammer is wrong.** `SAFE_HOVER` is suppressed when a briefed track exists; the
  briefed answer to losing the datum is to continue on the briefed track.
- **Progress is arc length, not a waypoint index.** An index is discrete state each agent advances
  independently, so it desyncs when a wide formation cuts a corner — and a lagging agent's
  briefed-track fallback then flies it *backwards*, away from the swarm.
