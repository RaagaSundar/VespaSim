# VespaSim sim-core

Simulation core for the drone swarm: brings up N PX4-flown agents in one simulator world and
exposes each agent on the topics in [interface/swarm_contract.md](../interface/swarm_contract.md).

## Status

| Capability | State |
|---|---|
| Swarm size from one config file | working |
| World boots, unique namespace per agent | working, verified at 8 and 15 agents |
| SDF templating (fixed size) | working |
| Runtime spawn / despawn | working |
| State, battery, health, roster topics | working |
| Command topic + acks | working |
| **Commands reaching a real autopilot** | **blocked: PX4 not built** |

PX4 needs a one-time dependency install that requires sudo:

```bash
bash ~/PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx
```

Everything runs inside WSL2 Ubuntu. The simulation engine is an external system dependency,
installed from the OS package manager at the release pinned in the toolchain notes; it is
already present on the dev box and is not vendored in this repository.

## Running the simulator

Every invocation goes through `sim_core/bin/vespasim`, the project's runtime driver. Nothing
else in the project or its docs calls the engine binary directly, so the engine can be
upgraded or swapped by editing that one file. Put it on your PATH:

```bash
export PATH="$PWD/sim_core/bin:$PATH"
```

## Quick start

Generate the world and inspect the swarm layout:

```bash
python3 sim_core/scripts/gen_world.py --print-ports
```

Boot the world headless and check namespacing:

```bash
sim_core/scripts/test_namespacing.sh 8
```

Run the bridge against a live world (needs a sim server already running):

```bash
python3 sim_core/scripts/run_bridge.py
```

## Developing against the contract without the simulator

`mock_swarm.py` publishes the entire contract with no simulator and no PX4. Agents move and
respond to commands, so anything downstream of the contract can be built and rehearsed
against it.

```bash
python3 sim_core/scripts/mock_swarm.py --count 5
python3 sim_core/scripts/mock_swarm.py --list-topics      # the contract surface
python3 sim_core/scripts/mock_swarm.py --churn 20         # agents join/leave every 20s
```

It reproduces the contract's wire format, topics, rates and semantics faithfully. It is
**not** flight dynamics: motion is first-order kinematics with no attitude dynamics, wind,
or autopilot. Use it to develop consumers, never to evaluate control behaviour.

## Validating the contract

`check_contract.py` validates whatever is currently publishing, mock or real:

```bash
python3 sim_core/scripts/check_contract.py                    # schema, rates, roster
python3 sim_core/scripts/check_contract.py --command-test 2   # per-agent addressing
```

`--command-test N` sends a takeoff to agent N and asserts two things: that agent N climbs,
**and that no other agent moves**. The second half is what catches a broadcast bug
pretending to be working per-agent control. This is the project's DONE bar in miniature,
and the same command validates the finished PX4 system later.

## Validating the airframe

`validate_flight_envelope.py` derives the thrust envelope from `models/<model>/model.sdf`
and checks recorded telemetry against it:

```bash
python3 sim_core/scripts/validate_flight_envelope.py            # envelope + warnings
python3 sim_core/scripts/validate_flight_envelope.py --csv flight.csv
```

Note the current airframe hovers at ~76% of maximum rotor speed (thrust-to-weight 1.74),
leaving ~24% headroom. Formation controllers that assume ~2.0 will saturate.

## Demo runbook

Run the visual demo small and the scale demo separately. Five agents with the GUI reads on
screen; fifteen headless proves capacity but looks like nothing.

```bash
# terminal 1 - world with GUI, small swarm
python3 sim_core/scripts/gen_world.py --count 5
export VESPASIM_ASSET_PATH=$PWD/models:$HOME/PX4-Autopilot/Tools/simulation/gz/models
vespasim sim -r --gui-config sim_core/config/viewer.config worlds/generated/vespa_swarm.sdf

# terminal 2 - bridge
python3 sim_core/scripts/run_bridge.py --count 5

# terminal 3 - watch the swarm
vespasim topic -e -t /vespa/swarm/roster

# terminal 4 - the money shot: command ONE agent
python3 sim_core/scripts/check_contract.py --command-test 3
```

The beat that lands is agent 3 climbing while agents 0-4 visibly stay on the ground: it
demonstrates real per-agent control and clean namespacing in one moment, and it is hard to
fake. Follow it by spawning a sixth agent mid-run and watching it appear in the roster
live, which most swarm demos cannot do because their size is fixed at launch.

For the scale claim, show numbers rather than pixels: `test_namespacing.sh 15` plus real
time factor and CPU, not a crowded viewport.

## Layout

```
bin/vespasim             runtime driver - the only place the engine binary is named
config/swarm.yaml        swarm size, formation, model type - the single source of truth
config/viewer.config     dark viewer layout - demo/recording preset, no start-up dialog
vespa_sim/runtime.py     adapter - the only module importing the engine's Python bindings
vespa_sim/config.py      validation + grid/line/circle/explicit formations
vespa_sim/ports.py       per-instance PX4 ports (see the 14549 clamp notes)
vespa_sim/world.py       renders worlds/vespa_swarm.sdf.jinja
vespa_sim/spawn.py       runtime spawn/despawn via the user-commands services
vespa_sim/bridge.py      sim <-> MAVLink, publishes the contract
scripts/                 CLIs and tests
```

Two boundaries keep the engine's identity out of the rest of the project, and both are
enforced rather than conventional: `check_no_engine_imports.py` fails the build if any module
outside `runtime.py` imports the engine package directly.

## Things that will bite you

- **`vespasim sdf -k` cannot validate the generated world.** It resolves `model://` through a
  callback only the engine installs at runtime, so every `<include>` reports "Unable to find
  uri" even when the asset path is correct. Booting the server is the real test.
- **A stale engine process invalidates every test**, because it keeps serving the old world
  and topics. The test scripts refuse to start if one is running. Clear it with
  `pkill -9 -x gz` — that argument is the engine's real process name, which is fixed by its
  package and is not something the wrapper can rename.
- **`OdometryPublisher` defaults to `<dimensions>2</dimensions>`**, which never writes
  `position.z` and emits vertical velocity as pure noise. A drone would silently report
  altitude 0 forever.
- **`LinearBatteryPlugin` without `<fix_issue_225>true</fix_issue_225>`** drains 100x too
  fast and reports percentage on 0..1 instead of 0..100.
- **PX4 clamps `udp_offboard_port_remote` to 14549 above instance 9**, so the conventional
  `14540+i` route silently stops distinguishing agents at 10+. We address agents on the
  port PX4 binds (`14580+i`) instead, and refuse to start on a route that cannot address
  the configured swarm.
