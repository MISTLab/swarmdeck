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
#   tools/sim_slot.sh --all python3 -u tools/sim_trial.py run ...   # 4+ robots
#
# Callers are served first come, first served. --all takes every slot (four or
# more robots need the whole machine; up to three fit in one slot). Slot 0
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

# First come, first served: every caller takes a ticket, and only the oldest
# live ticket may try for a slot. Without it a caller that polls loses every
# time to one that blocks, and a loop that chains runs re-takes the slot it
# just freed before any waiter wakes (singles waited two hours, 2026-11-14).
QUEUE="$LOCK.queue"
mkdir -p "$QUEUE"
chmod 1777 "$QUEUE" 2>/dev/null || true
ticket="$QUEUE/$(date +%s%N)-$$"
echo $$ > "$QUEUE/.$$"  # written whole before it is listed: an empty ticket reads as dead
mv "$QUEUE/.$$" "$ticket"
trap 'rm -f "$ticket"' EXIT

first() { # is this caller's ticket the oldest whose owner is alive?
  local other
  for other in $(ls "$QUEUE" | sort -n); do
    if [ "$QUEUE/$other" = "$ticket" ]; then return 0; fi
    if kill -0 "$(cat "$QUEUE/$other" 2>/dev/null)" 2>/dev/null; then return 1; fi
    rm -f "$QUEUE/$other"
  done
  return 0
}

slot=""
while [ -z "$slot" ]; do
  if first; then
    if [ "$all" = 1 ]; then
      if take -n "$LOCK.0" && take -n "$LOCK"; then
        slot=0
        for other in $(seq 1 $((SLOTS - 1))); do
          take -n "$LOCK.$other" || { slot=""; break; }
        done
      fi
      [ -n "$slot" ] || drop
    else
      for candidate in $(seq 0 $((SLOTS - 1))); do
        if take -n "$LOCK.$candidate"; then
          if [ "$candidate" != 0 ] || take -n "$LOCK"; then
            slot=$candidate
            break
          fi
          drop
        fi
      done
    fi
  fi
  [ -n "$slot" ] || sleep 1
done
rm -f "$ticket"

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
