#!/usr/bin/env bash
# Local checks to run before every push (there is no CI on GitHub).
#   tools/check.sh          fast: parameters, unit tests, shell syntax
#   tools/check.sh --sitl   also the SITL flights (needs a SITL binary: sim/get_sitl.sh or firmware/build.sh sitl, ~10 min)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
[ -f .venv/bin/activate ] && . .venv/bin/activate
python3 tools/check_params.py
python3 tools/check_params.py sim/sitl.param
for f in params/bench/*.param; do python3 tools/check_params.py "$f"; done   # each bench layer stands alone
bash -n sim/run_sitl.sh sim/get_sitl.sh firmware/build.sh tools/check.sh tools/doctor.sh
python3 -m pytest -q
if [ "${1:-}" = "--sitl" ]; then
    python3 -m pytest -q -m sitl
fi
echo "all checks passed"
