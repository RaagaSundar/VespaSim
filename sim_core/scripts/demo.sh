#!/usr/bin/env bash
# One-command demo driver.
#
#   sim_core/scripts/demo.sh mock [COUNT]   # contract-level demo, no simulator, no PX4
#   sim_core/scripts/demo.sh sim  [COUNT]   # real simulator world + bridge (headless)
#   sim_core/scripts/demo.sh gui  [COUNT]   # real simulator world + bridge + viewer
#
# mock : agents move and respond to commands. Kinematic only, NO autopilot.
#        Use to demo and rehearse the contract surface end to end.
# sim  : the real simulator. Physics and namespacing are real. Commands are REJECTED
#        until PX4 is built, because there is no autopilot to accept them.
# gui  : same as sim, with the viewer. Keep COUNT small (<=6) or rendering dominates.
#
# Leaves the stack running for exploration; Ctrl-C tears everything down.

set -uo pipefail
MODE="${1:-mock}"
COUNT="${2:-5}"
TARGET_AGENT="${TARGET_AGENT:-2}"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
PIDS=()

cd "$REPO" || exit 1

cleanup() {
  echo
  echo "--- shutting down ---"
  for p in "${PIDS[@]:-}"; do
    [[ -n "$p" ]] && kill "$p" 2>/dev/null
  done
  pkill -9 -x gz 2>/dev/null
  pkill -f mock_swarm.py 2>/dev/null
  wait 2>/dev/null
  echo "done."
}
trap cleanup EXIT INT TERM

banner() { echo; echo "=============== $* ==============="; }

# A leftover server keeps publishing the previous world, so every check below would
# silently validate stale state.
if pgrep -x gz >/dev/null 2>&1 || pgrep -f mock_swarm.py >/dev/null 2>&1; then
  echo "Something is already publishing:"
  pgrep -ax gz 2>/dev/null
  pgrep -af mock_swarm.py 2>/dev/null
  echo "Clear it first:  pkill -9 -x gz; pkill -f mock_swarm.py"
  exit 1
fi

case "$MODE" in
  mock)
    banner "MOCK DEMO - $COUNT agents, no simulator, no PX4"
    echo "Kinematic motion only. Proves the contract surface, NOT flight dynamics."
    python3 sim_core/scripts/mock_swarm.py --count "$COUNT" &
    PIDS+=($!)
    sleep 4
    ;;

  sim|gui)
    banner "SIMULATOR DEMO - $COUNT agents, real simulator physics"
    export GZ_SIM_RESOURCE_PATH="$REPO/models:$PX4_DIR/Tools/simulation/gz/models:$PX4_DIR/Tools/simulation/gz/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

    echo "[1/3] generating world"
    python3 sim_core/scripts/gen_world.py --count "$COUNT" | sed 's/^/      /'

    echo "[2/3] starting sim server"
    if [[ "$MODE" == "gui" ]]; then
      gz sim -r --gui-config "$REPO/sim_core/config/viewer.config" \
        "$REPO/worlds/generated/vespa_swarm.sdf" >/tmp/vespa_gz.log 2>&1 &
    else
      gz sim -s -r "$REPO/worlds/generated/vespa_swarm.sdf" >/tmp/vespa_gz.log 2>&1 &
    fi
    PIDS+=($!)

    for _ in $(seq 1 60); do
      gz topic -l 2>/dev/null | grep -q '^/world/vespa_swarm/clock$' && break
      sleep 0.5
    done
    if ! gz topic -l 2>/dev/null | grep -q '^/world/vespa_swarm/clock$'; then
      echo "      world failed to start:"; tail -20 /tmp/vespa_gz.log; exit 1
    fi
    echo "      world up"
    sleep 3

    echo "[3/3] starting contract bridge"
    python3 sim_core/scripts/run_bridge.py --count "$COUNT" >/tmp/vespa_bridge.log 2>&1 &
    PIDS+=($!)
    sleep 3

    if [[ ! -x "$PX4_DIR/build/px4_sitl_default/bin/px4" ]]; then
      echo
      echo "      NOTE: PX4 is not built, so no autopilot is attached to these agents."
      echo "      Physics, spawning and namespacing are real; commands will be REJECTED."
      echo "      Build it with: bash $PX4_DIR/Tools/setup/ubuntu.sh --no-nuttx && \\"
      echo "                     (cd $PX4_DIR && make px4_sitl_default)"
    fi
    ;;

  *)
    echo "usage: $0 [mock|sim|gui] [COUNT]" >&2
    exit 2
    ;;
esac

banner "CONTRACT CHECK + per-agent command test on agent $TARGET_AGENT"
python3 sim_core/scripts/check_contract.py --command-test "$TARGET_AGENT" --alt 6.0
RC=$?

banner "RESULT"
if [[ $RC -eq 0 ]]; then
  echo "Contract check PASSED."
else
  echo "Contract check FAILED (exit $RC) - see above."
fi

echo
echo "Stack is still running. Things to try:"
echo "  gz topic -l | grep vespa                  # the whole contract surface"
echo "  gz topic -e -t /vespa/swarm/roster        # live roster"
echo "  gz topic -e -t /vespa/agent/1/state       # one agent's telemetry"
echo
echo "Ctrl-C to tear everything down."
while true; do sleep 3600; done
