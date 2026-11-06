#!/usr/bin/env bash
# Start ArduPlane SITL with the Ensavid physics backend.
#
#   sim/run_sitl.sh [pilot|laptop] [extra arduplane args...]
#   VTOL=1 sim/run_sitl.sh pilot    # the tailsitter: params/tailsitter.param, standing on the tail
#
# pilot  : RC comes from the backend (like the CRSF receiver). GCS: tcp:127.0.0.1:5760 (= USB to the FC).
# laptop : no receiver RC, SERIAL1 streams MAVLink to UDP 14550 like the Pocket backpack does.
#          GCS: udpin:0.0.0.0:14550 (same as the real Pocket), RC via RC_CHANNELS_OVERRIDE.
#
# SITL binary: $ENSAVID_SITL_BIN, else a local build (firmware/build.sh sitl, same patched code as the
# board), else the prebuilt static one downloaded by sim/get_sitl.sh.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PROFILE="${1:-pilot}"
shift || true
HOME_LOC="${SITL_HOME:--35.363261,149.165230,584,0}"   # ArduPilot test field (CMAC); heading 0 = runway north

case "$PROFILE" in
    pilot)  BACKEND_ARGS=(); SERIAL1=(--serial1 tcp:2) ;;
    laptop) BACKEND_ARGS=(--no-rc); SERIAL1=(--serial1 udpclient:127.0.0.1:14550) ;;
    *) echo "unknown profile: $PROFILE (pilot|laptop)" >&2; exit 2 ;;
esac

if (exec 3<>/dev/tcp/127.0.0.1/5760) 2>/dev/null; then
    pids="$(ps -eo pid=,args= | awk '$2 ~ /arduplane(-sitl-[^ ]*)?$/ {print $1}' | xargs)"
    if [ -n "$pids" ]; then
        echo "TCP port 5760 is busy: SITL is still running (PID $pids). Ctrl+C in its terminal, or: kill -9 $pids" >&2
    else
        echo "TCP port 5760 is busy: another program listens on it (ss -ltnp 'sport = :5760')" >&2
    fi
    exit 1
fi
[ -f "$ROOT/.venv/bin/activate" ] && . "$ROOT/.venv/bin/activate"
BIN="$(cd "$ROOT" && python3 -c 'from ensavid.sim import sitl_binary; print(sitl_binary() or "")')"
if [ -z "$BIN" ]; then
    echo "no SITL binary: run sim/get_sitl.sh (download, no compiling) or firmware/build.sh sitl (build)" >&2
    exit 1
fi

RUN_DIR="$ROOT/.cache/sitl-run/$PROFILE"
mkdir -p "$RUN_DIR"
cd "$RUN_DIR"

heading="${HOME_LOC##*,}"
home_alt="$(echo "$HOME_LOC" | cut -d, -f3)"
# extra backend options, e.g. SIM_AIR="--wind 0 6 0 --turbulence 1.5 --temp-offset 15" or "--ground contacts"
# shellcheck disable=SC2086
[ -n "${VTOL:-}" ] && BACKEND_ARGS+=(--ground contacts)
python3 -m ensavid.sim.backend --heading "$heading" --home-alt "$home_alt" "${BACKEND_ARGS[@]}" ${SIM_AIR:-} &
BACKEND_PID=$!
trap 'kill $BACKEND_PID 2>/dev/null || true' EXIT

LAYERS="$( [ -n "${VTOL:-}" ] && echo "$ROOT/params/tailsitter.param," || true )"
DEFAULTS="$ROOT/params/baseline.param,$LAYERS$ROOT/params/profiles/$PROFILE-$( [ "$PROFILE" = pilot ] && echo crsf || echo mavlink ).param,$ROOT/sim/sitl.param"
# extra parameter files loaded last, comma separated, e.g. SIM_DEFAULTS=/path/trial.param
DEFAULTS="$DEFAULTS${SIM_DEFAULTS:+,$SIM_DEFAULTS}"
"$BIN" --model JSON:127.0.0.1 --home "$HOME_LOC" --defaults "$DEFAULTS" --wipe -I0 \
    --serial0 tcp:0 "${SERIAL1[@]}" "$@"
