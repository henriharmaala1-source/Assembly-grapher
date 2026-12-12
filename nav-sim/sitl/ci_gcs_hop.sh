#!/usr/bin/env bash
# The ground station COMMANDS a real ArduCopter SITL (GCS_PLAN M2), for CI
# (.github/workflows/sitl-linux.yml) or by hand from the repo root:
#
#   nav-sim/sitl/ci_gcs_hop.sh
#
# Expects ardupilot/build/sitl/bin/arducopter and ardupilot/Tools (or AP=...)
# and build/kestrel (or K=...). Two runs, each on a fresh SITL:
#
#   1. TOO EARLY: arm the moment the link is up. ArduPilot must refuse, and
#      the station must say why in ArduPilot's own words -- exit 4 and an
#      "Arm:" reason, or this fails.
#   2. A HOP: wait for the pre-arm checks and a position, GUIDED, arm, take
#      off to 5 m, LAND, and wait until it has disarmed itself. Exit 0 or fail.
#
# Writes sitl_ci/gcs_early.log, gcs_hop.log, gcs_hop.tlog and gcs_hop.png.
set -uo pipefail
ROOT=$(pwd)
AP=${AP:-$ROOT/ardupilot}
K=${K:-$ROOT/build/kestrel}
OUT=$ROOT/sitl_ci
mkdir -p "$OUT"
PARMS=$AP/Tools/autotest/default_params/copter.parm

sitl() {
  pkill -x arducopter 2>/dev/null; sleep 1
  ( cd "$OUT" && exec "$AP/build/sitl/bin/arducopter" --model + --speedup 1 -I0 -w \
        --defaults "$PARMS" > "$OUT/arducopter_gcs_$1.log" 2>&1 ) &
  SITL=$!
  sleep 2
}

sitl early
"$K" gcs --connect tcp:127.0.0.1:5760 --headless 0 --do "wait-link; arm" > "$OUT/gcs_early.log" 2>&1
RC=$?
kill $SITL 2>/dev/null; wait $SITL 2>/dev/null
grep -E '^\[do\]|--do' "$OUT/gcs_early.log"
if [ $RC -ne 4 ] || ! grep -q "Arm: " "$OUT/gcs_early.log"; then
  echo "::error::an early arm should be refused WITH ArduPilot's reason (exit $RC)"
  tail -20 "$OUT/gcs_early.log"
  exit 1
fi

sitl hop
"$K" gcs --connect tcp:127.0.0.1:5760 --headless 0 --tlog "$OUT/gcs_hop.tlog" --shot "$OUT/gcs_hop.png" \
    --do "wait-link; wait-ready 180; wait position 180; mode GUIDED; arm; takeoff 5; wait alt>4 60; \
          mode LAND; wait landed 120; wait disarmed 60" > "$OUT/gcs_hop.log" 2>&1
RC=$?
kill $SITL 2>/dev/null; wait $SITL 2>/dev/null
grep -E '^\[do\] (ok|FAILED|all)' "$OUT/gcs_hop.log"
if [ $RC -ne 0 ]; then
  echo "::error::kestrel gcs could not fly the hop (exit $RC)"
  tail -30 "$OUT/gcs_hop.log"
  exit 1
fi
