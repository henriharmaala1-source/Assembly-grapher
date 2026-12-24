#!/usr/bin/env bash
# BREAK THINGS ON PURPOSE before anything flies: each fault in turn against a
# fresh ArduCopter SITL, with the aircraft's own stack flying (`kestrel sitl
# --fault`), and a verdict per fault -- how long until it was SAFE (disarmed,
# LAND / RTL / BRAKE, or holding still and STAYING still), and whether it
# touched anything. From the repo root, or CI (.github/workflows/sitl-linux.yml):
#
#   nav-sim/sitl/ci_faults.sh [FAULT[+WHEN]...]   (default: all eight, and camera-stop
#                                                 again while hovering: camera-stop+still)
#
# Expects ardupilot/build/sitl/bin/arducopter, ardupilot/Tools and
# build/kestrel (AP= and K= override). Writes sitl_ci/fault_<kind>.log and
# sitl_ci/faults.txt. Exit 6 if any fault was not come through safely.
set -uo pipefail
ROOT=$(pwd)
AP=${AP:-$ROOT/ardupilot}
K=${K:-$ROOT/build/kestrel}
OUT=${OUT:-$ROOT/sitl_ci}
AT=${AT:-15}
mkdir -p "$OUT"
FAULTS=("$@")
[ ${#FAULTS[@]} -eq 0 ] && FAULTS=(camera-stop camera-stop+still depth-freeze vio-lost gps-lost gps-log-lost companion-crash link-stall gust)

: > "$OUT/faults.txt"
worst=0
for SPEC in "${FAULTS[@]}"; do
  # KIND+WHEN: the same fault, striking mid-leg (moving) or between legs (still).
  F=${SPEC%%+*}
  WHEN=""
  [ "$SPEC" != "$F" ] && WHEN="--fault-when ${SPEC#*+}"
  PARMS=$AP/Tools/autotest/default_params/copter.parm,$ROOT/nav-sim/sitl/kestrel_sitl.parm
  FLAG=""
  # The VIO is the position only GNSS-denied; losing it means something there.
  if [ "$F" = vio-lost ]; then PARMS=$PARMS,$ROOT/nav-sim/sitl/kestrel_vio.parm; FLAG=--vio; fi
  # The aircraft as it will fly: on the VIO, a GPS fitted only to be LOGGED.
  # Losing that GPS must change nothing.
  if [ "$F" = gps-log-lost ]; then
    PARMS=$PARMS,$ROOT/nav-sim/sitl/kestrel_vio.parm,$ROOT/nav-sim/sitl/kestrel_gpslog.parm; FLAG=--vio
  fi
  pkill -x arducopter 2>/dev/null; sleep 1
  ( cd "$OUT" && exec "$AP/build/sitl/bin/arducopter" --model + --speedup 1 -I0 -w \
        --defaults "$PARMS" > "$OUT/arducopter_fault_$SPEC.log" 2>&1 ) &
  SITL=$!
  sleep 3
  "$K" sitl $FLAG --lowres --seed 101 --fault "$F@$AT" $WHEN > "$OUT/fault_$SPEC.log" 2>&1
  RC=$?
  kill $SITL 2>/dev/null; wait $SITL 2>/dev/null
  V=$(grep -E '^\[sitl\] FAULT .*SAFE' "$OUT/fault_$SPEC.log" | tail -1)
  [ -z "$V" ] && V="[sitl] FAULT $SPEC: no verdict (exit $RC) -- $(tail -1 "$OUT/fault_$SPEC.log")"
  [ -n "$WHEN" ] && V="$V  ($WHEN)"
  echo "$V" | tee -a "$OUT/faults.txt"
  grep -E 'injected at|MOVING AGAIN|flew on|drifted' "$OUT/fault_$SPEC.log" | tee -a "$OUT/faults.txt"
  # The FC's estimator through the fault, into the job's own log: what a hold
  # rule for the faults the companion cannot see is chosen on.
  grep -E 'FC EKF' "$OUT/fault_$SPEC.log" | head -12
  if [ $RC -eq 6 ] || [ $RC -eq 3 ]; then
    worst=6
    # WHY, in the job's own log: what reacted, what the FC said, and the EKF at the end.
    echo "--- $SPEC failed: its last words"
    grep -E 'REACTED|\[sitl\] FC: |TOUCHED|COLLISION|VIO lost|FC mode' "$OUT/fault_$SPEC.log" | tail -25
    grep -E 'FC EKF|VIO error' "$OUT/fault_$SPEC.log" | tail -12
  fi
done
exit $worst
