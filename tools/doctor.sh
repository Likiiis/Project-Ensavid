#!/usr/bin/env bash
# Check what this computer needs for the simulation and say how to fix what is missing.
#   tools/doctor.sh
# Paste its output when asking for help with a failing setup.
set -u
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
fails=0
ok()   { printf '[ OK ] %s\n' "$1"; }
bad()  { printf '[FAIL] %s\n       fix: %s\n' "$1" "$2"; fails=$((fails + 1)); }
info() { printf '[INFO] %s\n' "$1"; }

info "system: $(sed -n 's/^PRETTY_NAME=//p' /etc/os-release 2>/dev/null | tr -d '"') $(uname -m)"
pkg="your package manager"; cxx="g++"
command -v apt-get >/dev/null && pkg="sudo apt-get install"
command -v dnf >/dev/null && { pkg="sudo dnf install"; cxx="gcc-c++"; }

# Python and the project package (needed for both the prebuilt and the compiled simulation)
if command -v python3 >/dev/null && python3 -c 'import sys; sys.exit(sys.version_info < (3, 10))'; then
    ok "python3 $(python3 -c 'import platform; print(platform.python_version())')"
else
    bad "python3 >= 3.10 missing" "$pkg python3"
fi
if [ -x .venv/bin/python ]; then
    ok "virtualenv .venv"
    if .venv/bin/python -c 'import ensavid, pymavlink' 2>/dev/null; then
        ok "ensavid + pymavlink installed in .venv"
    else
        bad "ensavid not installed in .venv" ". .venv/bin/activate && pip install -e '.[dev]'"
    fi
else
    bad "no .venv" "python3 -m venv .venv && . .venv/bin/activate && pip install -e '.[dev]'"
fi

# SITL binary: prebuilt (no compiling) or local build
bin="$( [ -x .venv/bin/python ] && .venv/bin/python -c 'from ensavid.sim import sitl_binary; print(sitl_binary() or "")' 2>/dev/null)"
if [ -n "$bin" ]; then
    ok "SITL binary: $bin"
    if "$bin" --help >/dev/null 2>&1 || [ $? -eq 1 ]; then ok "SITL binary starts"; else bad "SITL binary does not start" "sim/get_sitl.sh again, or firmware/build.sh sitl"; fi
else
    bad "no SITL binary" "sim/get_sitl.sh (download, Linux x86_64) or firmware/build.sh sitl (compile)"
fi

# SITL's MAVLink TCP port (the UDP ports 9002/9003/14550 cannot be probed this way)
if (exec 3<>/dev/tcp/127.0.0.1/5760) 2>/dev/null; then
    pids="$(ps -eo pid=,args= | awk '$2 ~ /arduplane(-sitl-[^ ]*)?$/ {print $1}' | xargs)"
    if [ -n "$pids" ]; then
        bad "TCP port 5760 busy: SITL still running (PID $pids)" "Ctrl+C in its terminal, or: kill -9 $pids (it ignores SIGTERM)"
    else
        bad "TCP port 5760 busy: another program listens on it" "find it with: ss -ltnp 'sport = :5760'"
    fi
fi

# Only needed to compile ArduPilot yourself (firmware/build.sh)
info "--- only for compiling (firmware/build.sh); skip if you use sim/get_sitl.sh ---"
for tool in git gcc g++; do
    if command -v "$tool" >/dev/null; then ok "$tool $("$tool" --version | head -1)"; else bad "$tool missing" "$pkg ${tool/g++/$cxx}"; fi
done
if [ -x .venv/bin/python ]; then
    empy="$(.venv/bin/python -c 'import em; print(em.__version__)' 2>/dev/null)"
    case "$empy" in
        3.3.4) ok "empy 3.3.4" ;;
        "") bad "empy missing" "pip install 'empy==3.3.4'" ;;
        *) bad "empy $empy (ArduPilot needs 3.3.4; 4.x breaks the build)" "pip install 'empy==3.3.4'" ;;
    esac
    for mod in pexpect future dronecan intelhex; do
        .venv/bin/python -c "import $mod" 2>/dev/null && ok "python module $mod" || bad "python module $mod missing" "pip install $mod"
    done
fi
free_gb="$(df -Pk . | awk 'NR==2 {print int($4/1048576)}')"
if [ "$free_gb" -ge 3 ]; then ok "free disk ${free_gb} GB"; else bad "only ${free_gb} GB free (ArduPilot needs ~3 GB)" "free some space"; fi
if [ -d .cache/ardupilot/.git ]; then
    missing="$(git -C .cache/ardupilot submodule status 2>/dev/null | grep -c '^-')"
    [ "$missing" = 0 ] && ok "ArduPilot submodules" || bad "$missing ArduPilot submodules not checked out" "git -C .cache/ardupilot submodule update --init --recursive --depth 1"
fi

echo
[ "$fails" -eq 0 ] && echo "all good" || echo "$fails problem(s) above"
exit $(( fails > 0 ))
