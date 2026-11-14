#!/usr/bin/env bash
# tools/sim_slot.sh [--all] COMMAND...: run COMMAND holding a simulation slot.
#
# The machine runs up to three simulation stacks side by side, one per slot
# (deploy/sim_slot.py). This waits for a free slot, exports
# SWARMDECK_SIM_SLOT (which moves the stack's host ports and reset directory)
# and, in slots 1 and 2, a COMPOSE_PROJECT of its own, runs COMMAND, and
# frees the slot when COMMAND exits. COMMAND must tear its stack down.
#
#   tools/sim_slot.sh python3 -u tools/sim_trial.py run --scenario ... --label X
#   tools/sim_slot.sh --all python3 -u tools/sim_trial.py run ...   # 3+ robots
#
# --all takes every slot: a multi-robot stack needs the whole machine. Slot 0
# also takes the old single lock, /tmp/swarmdeck-sim.lock, so a caller that
# still uses `flock /tmp/swarmdeck-sim.lock` and a slot-0 run exclude each other.
set -euo pipefail

LOCK="${SWARMDECK_SIM_LOCK:-/tmp/swarmdeck-sim.lock}"
SLOTS=3
held=()

take() { # take "-n"|"" FILE: lock FILE on a descriptor of its own
  local fd
  exec {fd}>>"$2"
  if flock $1 "$fd"; then
    held+=("$fd")
    return 0
  fi
  exec {fd}>&-
  return 1
}

drop() {
  local fd
  for fd in "${held[@]}"; do exec {fd}>&-; done
  held=()
}

all=0
if [ "${1:-}" = "--all" ]; then
  all=1
  shift
fi
if [ $# -eq 0 ]; then
  echo "usage: tools/sim_slot.sh [--all] COMMAND..." >&2
  exit 2
fi

if [ "$all" = 1 ]; then
  # Always in this order, so two --all callers cannot wait on each other.
  slot=0
  take "" "$LOCK.0"
  take "" "$LOCK"
  for other in $(seq 1 $((SLOTS - 1))); do take "" "$LOCK.$other"; done
else
  slot=""
  while [ -z "$slot" ]; do
    for candidate in $(seq 0 $((SLOTS - 1))); do
      if take -n "$LOCK.$candidate"; then
        if [ "$candidate" != 0 ] || take -n "$LOCK"; then
          slot=$candidate
          break
        fi
        drop
      fi
    done
    [ -n "$slot" ] || sleep 2
  done
fi

export SWARMDECK_SIM_SLOT=$slot
if [ "$slot" != 0 ]; then
  export COMPOSE_PROJECT="${COMPOSE_PROJECT:-swarmdeck}-slot$slot"
fi
echo "[sim_slot] slot $slot$([ "$all" = 1 ] && echo ' (all slots)'), project ${COMPOSE_PROJECT:-swarmdeck}, server http://127.0.0.1:$((8080 + 100 * slot))" >&2

# COMMAND does not inherit the locks: a process it left behind would keep the slot.
closing=""
for fd in "${held[@]}"; do closing+=" $fd>&-"; done
set +e
eval '"$@"'"$closing"
exit $?
