#!/usr/bin/env bash
# Shared helpers for finding and killing simulator server processes.
# Source this; do not execute it.
#
# WHY THIS EXISTS
# ---------------
# The simulator's `gz` launcher is a Ruby script, so the running server's process COMM is
# "ruby" while only its ARGV says "gz sim". Every name-based check therefore silently
# matches nothing:
#
#     pgrep -x gz      -> no match, server still running
#     pkill -9 -x gz   -> kills nothing
#
# A stale server keeps serving the PREVIOUS world and its topics, so a test that thinks it
# started clean actually validates leftover state. That is how an 8-agent run reported 16
# agents: a 15-agent world from an earlier run was still publishing.
#
# Matching on ARGV instead of COMM is the fix. `$2 == "gz" && $3 == "sim"` is deliberately
# exact so this never matches the shell or editor that merely mentions "gz sim" in its own
# command line, which is what makes `pkill -f 'gz sim'` unsafe (it kills its own caller).

# Print the PIDs of running simulator servers, one per line.
sim_pids() {
  ps -eo pid,args --no-headers 2>/dev/null | awk '$2 == "gz" && $3 == "sim" { print $1 }'
}

# Print pid + full command for each, for diagnostics.
sim_ps() {
  ps -eo pid,args --no-headers 2>/dev/null | awk '$2 == "gz" && $3 == "sim" { print }'
}

# Kill every simulator server. Always returns 0 so `set -e` callers are not tripped.
sim_kill() {
  local pids
  pids="$(sim_pids)"
  if [ -n "$pids" ]; then
    # shellcheck disable=SC2086
    kill -9 $pids 2>/dev/null
    sleep 1
  fi
  return 0
}

# Exit non-zero if anything is already publishing, with an explanation.
# Callers use this as a precondition so results can never reflect stale state.
sim_assert_clean() {
  local pids
  pids="$(sim_pids)"
  if [ -n "$pids" ]; then
    echo "A simulator server is already running:" >&2
    sim_ps >&2
    echo >&2
    echo "It is still serving its own world and topics, so this run would validate stale" >&2
    echo "state rather than the world it just generated. Stop it first:" >&2
    echo "    source sim_core/scripts/_sim_procs.sh && sim_kill" >&2
    return 1
  fi
  return 0
}
