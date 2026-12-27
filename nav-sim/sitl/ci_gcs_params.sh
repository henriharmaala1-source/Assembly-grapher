#!/usr/bin/env bash
# The ground station's PARAMETERS against a real ArduCopter SITL (GCS_PLAN
# M3), for CI (.github/workflows/sitl-linux.yml) or by hand from the repo root:
#
#   nav-sim/sitl/ci_gcs_params.sh
#
# Expects ardupilot/build/sitl/bin/arducopter and ardupilot/Tools (or AP=...),
# build/kestrel (or K=...) and a python with pymavlink (or PY=...). One SITL:
#
#   1. FETCH: the whole list to a .parm file; pymavlink then fetches the same
#      list on its own link and every name and value must be equal.
#   2. ROUND TRIP: load that file back -- nothing may need changing -- and
#      save again: the same bytes, but for the autopilot's own counters.
#   3. LOAD + CHECK: a file that sets EK3_SRC1_VELXY 6 (and tries to copy an
#      accelerometer offset, which must be refused). Every set must echo, the
#      check must print the companion's exact VELXY line and exit 5, and
#      pymavlink must read 6 back -- and the old offset.
#
# Writes sitl_ci/gcs_params*.{log,parm,tlog,png}.
set -uo pipefail
ROOT=$(pwd)
AP=${AP:-$ROOT/ardupilot}
K=${K:-$ROOT/build/kestrel}
PY=${PY:-$(command -v python3)}
OUT=$ROOT/sitl_ci
mkdir -p "$OUT"
PARMS=$AP/Tools/autotest/default_params/copter.parm
REF=$ROOT/nav-sim/sitl/pymav_params.py
echo "python: $PY"

pkill -x arducopter 2>/dev/null; sleep 1
( cd "$OUT" && exec "$AP/build/sitl/bin/arducopter" --model + --speedup 1 -I0 -w \
      --defaults "$PARMS" > "$OUT/arducopter_gcs_params.log" 2>&1 ) &
SITL=$!
trap 'kill $SITL 2>/dev/null' EXIT
sleep 2
fail() { echo "::error::$1"; [ -n "${2:-}" ] && tail -30 "$2"; exit 1; }

# 1. Fetch, and pymavlink's own fetch must agree.
"$K" gcs --connect tcp:127.0.0.1:5760 --headless 0 --tlog "$OUT/gcs_params.tlog" \
    --params-save "$OUT/gcs_params.parm" --map params --shot "$OUT/gcs_params.png" > "$OUT/gcs_params.log" 2>&1
RC=$?
grep -E '^\[params\]' "$OUT/gcs_params.log"
[ $RC -eq 0 ] || fail "kestrel gcs --params-save failed (exit $RC)" "$OUT/gcs_params.log"
"$PY" -I "$REF" --connect tcp:127.0.0.1:5762 --compare "$OUT/gcs_params.parm" --ignore STAT_ \
    || fail "kestrel's parameter list is not pymavlink's"

# 2. Round trip.
"$K" gcs --connect tcp:127.0.0.1:5760 --headless 0 --params-load "$OUT/gcs_params.parm" \
    --params-save "$OUT/gcs_params2.parm" > "$OUT/gcs_params_rt.log" 2>&1
RC=$?
grep -E '^\[params\] [^ ]' "$OUT/gcs_params_rt.log"
[ $RC -eq 0 ] || fail "loading the station's own file failed (exit $RC)" "$OUT/gcs_params_rt.log"
grep -q ": 0 to change" "$OUT/gcs_params_rt.log" || fail "the station's own file should change nothing" \
    "$OUT/gcs_params_rt.log"
diff <(grep -v '^STAT_' "$OUT/gcs_params.parm") <(grep -v '^STAT_' "$OUT/gcs_params2.parm") \
    || fail "save -> load -> save is not the same file"
echo "round trip: the same $(grep -vc '^#' "$OUT/gcs_params.parm") parameters, byte for byte (STAT_* aside)"

# 3. Load a bad setting, and the check must catch it in the companion's words.
ACC=$(grep '^INS_ACCOFFS_X,' "$OUT/gcs_params.parm" | cut -d, -f2)
printf '# a vision setup with one known-bad value\nEK3_SRC1_VELXY,6\nEK3_SRC1_POSXY,6\nVISO_TYPE,3\nFS_GCS_ENABLE,1\nINS_ACCOFFS_X,0.25\n' \
    > "$OUT/gcs_params_bad.parm"
"$K" gcs --connect tcp:127.0.0.1:5760 --headless 0 --params-load "$OUT/gcs_params_bad.parm" \
    --check-gnss-denied > "$OUT/gcs_params_check.log" 2>&1
RC=$?
grep -E '^\[(params|check)\]' "$OUT/gcs_params_check.log"
[ $RC -eq 5 ] || fail "--check-gnss-denied should exit 5 on EK3_SRC1_VELXY 6 (exit $RC)" "$OUT/gcs_params_check.log"
LINE="!! EK3_SRC1_VELXY 6: fusing kestrel's VIO velocity made the EKF DIVERGE in SITL (4.7.2: 20-141 m, walls hit every run). Set 0: position only."
grep -qF "[check] $LINE" "$OUT/gcs_params_check.log" || fail "the check did not print the companion's VELXY line"
grep -q "skip  INS_ACCOFFS_X" "$OUT/gcs_params_check.log" || fail "a calibration value was not refused"
grep -q "loaded: 4 of 4 verified" "$OUT/gcs_params_check.log" || fail "not every set was echoed" \
    "$OUT/gcs_params_check.log"
# Two fetches a second or more apart, and some 10 s after it boots the autopilot changes its own list: it finds
# where it is, sets COMPASS_DEC, and shows six ARMING_ more (2026-12-26: 1374 against 1380). Both again, then.
HELD=no
for TRY in 1 2 3; do
    "$K" gcs --connect tcp:127.0.0.1:5760 --headless 0 --params-save "$OUT/gcs_params3.parm" > /dev/null 2>&1
    "$PY" -I "$REF" --connect tcp:127.0.0.1:5762 --compare "$OUT/gcs_params3.parm" --ignore STAT_ \
        --expect EK3_SRC1_VELXY=6 --expect VISO_TYPE=3 --expect "INS_ACCOFFS_X=$ACC" && { HELD=yes; break; }
    echo "try $TRY: not the same; both again in 5 s"
    sleep 5
done
[ $HELD = yes ] || fail "the autopilot does not hold what the station said it set"
echo "gcs params: fetch = pymavlink, round trip, load verified, check caught EK3_SRC1_VELXY 6"
