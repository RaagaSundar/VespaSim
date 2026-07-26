#!/usr/bin/env bash
# Verify the simulator side of the swarm: world boots, every agent exists as a distinct model,
# and every agent's telemetry topics are uniquely namespaced. Needs NO PX4 -- this tests
# requirements 1 (spawner) and 2 (namespacing) in isolation.
#
#   sim_core/scripts/test_namespacing.sh [COUNT]
#
# Exit 0 = pass. Any collision or missing topic = non-zero.

set -uo pipefail
COUNT="${1:-8}"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
WORLD_NAME="vespa_swarm"
WORLD_SDF="$REPO/worlds/generated/${WORLD_NAME}.sdf"

export GZ_SIM_RESOURCE_PATH="$REPO/models:$PX4_DIR/Tools/simulation/gz/models:$PX4_DIR/Tools/simulation/gz/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

fail() { echo "FAIL: $*" >&2; FAILED=1; }
FAILED=0

cleanup() {
  if [[ -n "${GZ_PID:-}" ]] && kill -0 "$GZ_PID" 2>/dev/null; then
    kill "$GZ_PID" 2>/dev/null
    wait "$GZ_PID" 2>/dev/null
  fi
  # Match the engine's executable name exactly. A -f pattern also matches this
  # script's own `bash -c` command line, so pkill -f kills the very shell running it.
  pkill -9 -x gz 2>/dev/null
  return 0
}
trap cleanup EXIT

# A server left over from a previous run still owns the world name and keeps publishing
# the OLD topics. Every check below would then pass against stale state. Refuse to start.
if pgrep -x gz >/dev/null 2>&1; then
  echo "A simulator process is already running:" >&2
  pgrep -ax gz >&2
  echo "Refusing to run: results would reflect the stale world, not this one." >&2
  echo "Stop it with:  pkill -9 -x gz" >&2
  exit 1
fi

echo "=== generating world for $COUNT agents ==="
python3 "$REPO/sim_core/scripts/gen_world.py" --count "$COUNT" >/dev/null || {
  echo "world generation failed"; exit 1; }
[[ -f "$WORLD_SDF" ]] || { echo "no world SDF at $WORLD_SDF"; exit 1; }

echo "=== validating SDF is well-formed XML ==="
# NOTE: the engine's `sdf -k` check is NOT usable here. It resolves model:// via an sdf::setFindCallback
# that only the engine installs at runtime, so every <include> reports "Unable to find uri"
# even when GZ_SIM_RESOURCE_PATH is correct. Well-formedness here; the server boot below
# is the real semantic test.
if ! python3 -c "import sys,xml.etree.ElementTree as ET; ET.parse(sys.argv[1])" "$WORLD_SDF"; then
  echo "world SDF is not well-formed XML"; exit 1
fi
echo "XML OK"

echo "=== starting headless sim server ==="
gz sim -s -r -v 2 "$WORLD_SDF" >/tmp/vespa_gz.log 2>&1 &
GZ_PID=$!

# Wait for the world to advertise its clock rather than sleeping a fixed amount.
for _ in $(seq 1 40); do
  if gz topic -l 2>/dev/null | grep -q "^/world/${WORLD_NAME}/clock$"; then break; fi
  if ! kill -0 "$GZ_PID" 2>/dev/null; then
    echo "simulation server died during startup:"; tail -30 /tmp/vespa_gz.log; exit 1
  fi
  sleep 0.5
done

if ! gz topic -l 2>/dev/null | grep -q "^/world/${WORLD_NAME}/clock$"; then
  echo "world never came up:"; tail -30 /tmp/vespa_gz.log; exit 1
fi
echo "world is up"

sleep 3   # let odometry/battery publishers advertise

TOPICS="$(gz topic -l 2>/dev/null)"

echo
echo "=== checking per-agent topic namespacing ==="
for ((i=0; i<COUNT; i++)); do
  name="vespa_x500_${i}"
  odom="/model/${name}/odometry"
  batt="/model/${name}/battery/vespa_pack/state"

  grep -qx "$odom" <<<"$TOPICS" || fail "missing odometry topic for agent $i: $odom"
  grep -qx "$batt" <<<"$TOPICS" || fail "missing battery topic for agent $i: $batt"
done

# Uniqueness: exactly COUNT odometry topics, no more, no fewer.
N_ODOM=$(grep -cE '^/model/vespa_x500_[0-9]+/odometry$' <<<"$TOPICS")
N_UNIQ=$(grep -E '^/model/vespa_x500_[0-9]+/odometry$' <<<"$TOPICS" | sort -u | wc -l)
echo "odometry topics: found=$N_ODOM unique=$N_UNIQ expected=$COUNT"
[[ "$N_ODOM" -eq "$COUNT" ]] || fail "expected $COUNT odometry topics, found $N_ODOM"
[[ "$N_UNIQ" -eq "$N_ODOM" ]] || fail "duplicate odometry topic names ($N_ODOM found, $N_UNIQ unique)"

echo
echo "=== verifying odometry carries real 3D data (dimensions=3) ==="
# With the default <dimensions>2</dimensions>, OdometryPublisher NEVER writes
# pose.position.z, so protobuf omits the field entirely (proto3 drops zero-valued
# scalars). Its mere presence with a non-zero value proves 3D mode is active.
#
# Do NOT assert z is near the 0.20 spawn height: the airframe spawns slightly above its
# resting height and settles under gravity to about -0.013, which is correct physics.
SAMPLE=$(timeout 8 gz topic -e -t "/model/vespa_x500_0/odometry" -n 3 2>/dev/null)
if [[ -z "$SAMPLE" ]]; then
  fail "no odometry messages received on agent 0"
else
  Z=$(grep -A4 'position' <<<"$SAMPLE" | grep -m1 -E '^\s*z:' | awk '{print $2}')
  echo "agent 0 reported z = ${Z:-<absent>}"
  if [[ -z "$Z" ]]; then
    fail "odometry has no z field: OdometryPublisher is in 2D mode, altitude never reports"
  elif ! awk -v z="$Z" 'BEGIN{ if (z < 0) z = -z; exit (z > 1e-9) ? 0 : 1 }'; then
    fail "odometry z is exactly 0: OdometryPublisher is in 2D mode"
  fi
fi

echo
echo "=== verifying distinct agents report distinct positions ==="
X0=$(timeout 6 gz topic -e -t "/model/vespa_x500_0/odometry" -n 1 2>/dev/null | grep -A4 position | grep -m1 -E '^\s*x:' | awk '{print $2}')
X1=$(timeout 6 gz topic -e -t "/model/vespa_x500_1/odometry" -n 1 2>/dev/null | grep -A4 position | grep -m1 -E '^\s*x:' | awk '{print $2}')
echo "agent0 x=${X0:-?}  agent1 x=${X1:-?}"
# Pass values via -v, never by string interpolation: negative coordinates produce
# sequences like (-6--2) which awk parses as its decrement operator, not subtraction.
if [[ -n "$X0" && -n "$X1" ]]; then
  awk -v a="$X0" -v b="$X1" 'BEGIN{ d = a - b; exit ((d*d) > 0.25) ? 0 : 1 }' || \
    fail "agents 0 and 1 report the same x: topics are not actually separate"
else
  fail "could not sample both agents' positions"
fi

echo
echo "=== battery sanity (fix_issue_225 => percentage on 0..100) ==="
BSAMPLE=$(timeout 8 gz topic -e -t "/model/vespa_x500_0/battery/vespa_pack/state" -n 2 2>/dev/null)
if [[ -z "$BSAMPLE" ]]; then
  fail "no battery messages on agent 0"
else
  PCT=$(grep -m1 -E '^\s*percentage:' <<<"$BSAMPLE" | awk '{print $2}')
  echo "agent 0 battery percentage = ${PCT:-<none>}"
  if [[ -n "$PCT" ]] && awk -v p="$PCT" 'BEGIN{ exit (p <= 1.5) ? 0 : 1 }'; then
    fail "battery percentage=$PCT is on a 0..1 scale: fix_issue_225 is not taking effect"
  fi
fi

echo
if [[ "$FAILED" -eq 0 ]]; then
  echo "PASS: $COUNT agents, unique namespaces, 3D odometry, battery live."
else
  echo "FAILURES DETECTED (see above)"
fi
exit "$FAILED"
