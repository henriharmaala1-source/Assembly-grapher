#!/usr/bin/env bash
# DRONE IN A BOX: `kestrel dock` sorties against a fresh ArduCopter SITL each,
# with the camera (ArduPilot's precision landing on the pad's marker) and
# without it (GNSS alone, the baseline). From the repo root, or CI:
#
#   nav-sim/sitl/ci_dock.sh [SEED...]              (default: 1 2 3 4)
#
# CAMERA=0 runs only the baseline, CAMERA=1 only the camera (default both).
# EXTRA="--gps-error 0.8 --wind 8 ..." is passed to every sortie.
# Expects ardupilot/build/sitl/bin/arducopter, ardupilot/Tools and
# build/kestrel (AP= and K= override). Writes sitl_ci/dock_<seed>_<arm>.log,
# sitl_ci/dock.csv and sitl_ci/dock.txt. Exit 8 if any CAMERA sortie did not
# dock (the baseline missing is the point of it, not a failure).
set -uo pipefail
ROOT=$(pwd)
AP=${AP:-$ROOT/ardupilot}
K=${K:-$ROOT/build/kestrel}
OUT=${OUT:-$ROOT/sitl_ci}
CAMERA=${CAMERA:-both}
mkdir -p "$OUT"
SEEDS=("$@")
[ ${#SEEDS[@]} -eq 0 ] && SEEDS=(1 2 3 4)
ARMS=(cam base)
[ "$CAMERA" = 1 ] && ARMS=(cam)
[ "$CAMERA" = 0 ] && ARMS=(base)

: > "$OUT/dock.txt"
worst=0
for S in "${SEEDS[@]}"; do
  for ARM in "${ARMS[@]}"; do
    FLAG=""
    [ "$ARM" = base ] && FLAG=--no-camera
    PARMS=$AP/Tools/autotest/default_params/copter.parm,$ROOT/nav-sim/sitl/kestrel_sitl.parm,$ROOT/nav-sim/sitl/kestrel_dock.parm
    pkill -x arducopter 2>/dev/null; sleep 1
    ( cd "$OUT" && exec "$AP/build/sitl/bin/arducopter" --model + --speedup 1 -I0 -w \
          --defaults "$PARMS" > "$OUT/arducopter_dock_${S}_$ARM.log" 2>&1 ) &
    SITL=$!
    sleep 3
    "$K" dock --seed "$S" $FLAG ${EXTRA:-} --csv "$OUT/dock.csv" --shot "$OUT/dock_${S}_$ARM" > "$OUT/dock_${S}_$ARM.log" 2>&1
    RC=$?
    kill $SITL 2>/dev/null; wait $SITL 2>/dev/null
    V=$(grep -E '^\[dock\] RESULT' "$OUT/dock_${S}_$ARM.log" | tail -1)
    [ -z "$V" ] && V="[dock] RESULT none (exit $RC) -- $(tail -1 "$OUT/dock_${S}_$ARM.log")"
    echo "seed $S $ARM: $V" | tee -a "$OUT/dock.txt"
    grep -E '^\[dock\] touchdown' "$OUT/dock_${S}_$ARM.log" | tee -a "$OUT/dock.txt"
    if [ "$ARM" = cam ] && [ $RC -ne 0 ]; then worst=8; fi
  done
done
exit $worst
