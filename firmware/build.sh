#!/usr/bin/env bash
# Build ArduPlane for this project: pinned release + firmware/patches/*.patch.
#
#   firmware/build.sh sitl     # SITL binary for sim/run_sitl.sh (same patched code as the board)
#   firmware/build.sh board    # MatekF405-Wing: .apj and _with_bl.hex in .cache/firmware-out/
#   firmware/build.sh all
#
# Source tree: .cache/ardupilot (cloned on first use, tag Plane-<VERSION> from ardupilot.version).
# Tracked files in that tree are reset before the patches are applied: do not edit it by hand,
# put changes into a new patch instead.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
TARGET="${1:-}"
case "$TARGET" in sitl|board|all) ;; *) echo "usage: $0 sitl|board|all" >&2; exit 2 ;; esac

VERSION="$(sed -n 's/^VERSION=//p' "$ROOT/ardupilot.version")"
BOARD="$(sed -n 's/^TARGET=//p' "$ROOT/ardupilot.version")"
TAG="Plane-$VERSION"
SRC="$ROOT/.cache/ardupilot"
TOOLCHAIN="$ROOT/.cache/toolchain/gcc-arm-none-eabi-10-2020-q4-major"
OUT="$ROOT/.cache/firmware-out"

if [ ! -d "$SRC/.git" ]; then
    git clone --depth 1 --branch "$TAG" https://github.com/ArduPilot/ardupilot.git "$SRC"
    git -C "$SRC" submodule update --init --recursive --depth 1 --jobs 4
fi
have="$(git -C "$SRC" describe --tags --exact-match HEAD 2>/dev/null | grep -x "$TAG" || true)"
if [ -z "$have" ] && ! git -C "$SRC" tag --points-at HEAD | grep -qx "$TAG"; then
    echo "$SRC is not at $TAG; remove it and re-run to clone the pinned version" >&2
    exit 1
fi

git -C "$SRC" checkout -q -- .
for p in "$ROOT"/firmware/patches/*.patch; do
    [ -e "$p" ] || continue
    echo "applying $(basename "$p")"
    git -C "$SRC" apply "$p"
done

[ -f "$ROOT/.venv/bin/activate" ] && . "$ROOT/.venv/bin/activate"
python3 -c "import em, pexpect, dronecan, intelhex" 2>/dev/null || {
    echo "missing python build deps: pip install 'empy==3.3.4' pexpect future dronecan intelhex" >&2; exit 1; }

cd "$SRC"
build_sitl() {
    ./waf configure --board sitl
    ./waf plane
}
build_board() {
    if ! command -v arm-none-eabi-gcc >/dev/null; then
        if [ ! -x "$TOOLCHAIN/bin/arm-none-eabi-gcc" ]; then
            mkdir -p "$ROOT/.cache/toolchain"
            curl -sSL https://firmware.ardupilot.org/Tools/STM32-tools/gcc-arm-none-eabi-10-2020-q4-major-x86_64-linux.tar.bz2 \
                | tar xj -C "$ROOT/.cache/toolchain"
        fi
        export PATH="$TOOLCHAIN/bin:$PATH"
    fi
    ./waf configure --board "$BOARD"
    ./waf plane
    mkdir -p "$OUT"
    cp "build/$BOARD/bin/arduplane.apj" "build/$BOARD/bin/arduplane_with_bl.hex" "$OUT/"
    {
        echo "ArduPlane $VERSION ($TAG) for $BOARD"
        echo "patches:"; ls "$ROOT"/firmware/patches/*.patch 2>/dev/null | xargs -r -n1 basename | sed 's/^/  /'
        (cd "$OUT" && sha256sum arduplane.apj arduplane_with_bl.hex)
    } > "$OUT/BUILD_INFO.txt"
    cat "$OUT/BUILD_INFO.txt"
}
case "$TARGET" in
    sitl) build_sitl ;;
    board) build_board ;;
    all) build_sitl; build_board ;;
esac
