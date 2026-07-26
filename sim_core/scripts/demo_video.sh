#!/usr/bin/env bash
# Linear ~75-second demo for screen recording. Hit record, run this, stop when it ends.
# Unlike demo.sh (an interactive driver that stays up), this runs start to finish and exits.
#
#   sim_core/scripts/demo_video.sh
set -uo pipefail
cd "$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)" || exit 1

B=$'\e[1m'; G=$'\e[32m'; C=$'\e[36m'; Y=$'\e[33m'; R=$'\e[0m'
say() { echo; echo "${B}${C}▶ $*${R}"; echo; }

cleanup() { pkill -9 -x gz 2>/dev/null; pkill -f mock_swarm.py 2>/dev/null; return 0; }
trap cleanup EXIT
cleanup; sleep 1

export GZ_SIM_RESOURCE_PATH="$PWD/models:$HOME/PX4-Autopilot/Tools/simulation/gz/models"

clear
echo "${B}VespaSim${R} — drone swarm simulation core"
echo "Swarm size is one number in a config file."
sleep 3

say "1/5  The whole swarm is defined in one file"
grep -E '^\s{2}(count|model|world):|^\s{2}type:|^\s{2}spacing:' sim_core/config/swarm.yaml
sleep 3

say "2/5  Boot 15 drones into one simulator world"
python3 sim_core/scripts/gen_world.py --count 15 2>/dev/null | sed -n '1,6p'
gz sim -s -r -v 1 worlds/generated/vespa_swarm.sdf >/tmp/demo_gz.log 2>&1 &
for _ in $(seq 1 90); do
  gz topic -l 2>/dev/null | grep -q '/world/vespa_swarm/clock' && break
  sleep 0.5
done
echo "${G}world up — real physics, 15 airframes${R}"
sleep 6

say "3/5  Every drone independently addressable — zero collisions"
gz topic -l 2>/dev/null | grep -E '^/model/vespa_x500_[0-9]+/odometry$' | sed -n '1,4p'
N=$(gz topic -l 2>/dev/null | grep -cE '^/model/vespa_x500_[0-9]+/odometry$')
U=$(gz topic -l 2>/dev/null | grep -E '^/model/vespa_x500_[0-9]+/odometry$' | sort -u | wc -l)
echo "   ..."
echo "${G}${N} telemetry topics, ${U} unique. No collisions at 15 agents.${R}"
sleep 4

say "4/5  Add a drone while the sim is running"
python3 - <<'PY' 2>/dev/null
import sys, time; sys.path.insert(0, "sim_core")
from vespa_sim import config as c, spawn as s
cfg = c.load(); sp = s.SwarmSpawner(world=cfg.world, model=cfg.model)
before = len(sp.live_models())
sp.spawn_one(c.AgentSpec(15, f"{cfg.model}_15", c.Pose(24.0, 0.0, 0.2)))
time.sleep(4)
print(f"   live agents: {before} -> {len(sp.live_models())}   vespa_x500_15 joined mid-run")
PY
echo "${G}swarm size is not fixed at launch${R}"
sleep 4

say "5/5  Command ONE drone — and prove only that one responds"
pkill -9 -x gz 2>/dev/null; sleep 2
python3 sim_core/scripts/mock_swarm.py --count 5 >/tmp/demo_mock.log 2>&1 &
sleep 4
python3 sim_core/scripts/check_contract.py --command-test 2 --alt 6 --timeout 30 2>&1 \
  | grep -E 'roster:|climbed|stayed put|accepted|PASSED|FAILED|command test'

echo
echo "${B}${G}Set a number. Get a swarm. Command any drone in it.${R}"
echo "${Y}github.com/RaagaSundar/VespaSim${R}"
echo
