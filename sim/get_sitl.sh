#!/usr/bin/env bash
# Download the prebuilt static ArduPlane SITL (with this repo's firmware patches) instead of compiling
# ArduPilot. Linux x86_64 only. Fetched with git from the "prebuilt" branch (works for this private
# repo with your normal git access). The checksum comes from sim/prebuilt-sitl.sha256 on this branch.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SUMS="$ROOT/sim/prebuilt-sitl.sha256"
NAME="$(awk 'NR==1 {print $2}' "$SUMS")"
WANT="$(awk 'NR==1 {print $1}' "$SUMS")"
BUILT_WITH="$(sed -n 's/^patches-sha256: //p' "$SUMS")"
REMOTE="${ENSAVID_PREBUILT_REMOTE:-origin}"
DEST="$ROOT/.cache/sitl-prebuilt"

if [ "$(uname -s)-$(uname -m)" != "Linux-x86_64" ]; then
    echo "the prebuilt SITL is for Linux x86_64 only (this is $(uname -s)-$(uname -m)); use firmware/build.sh sitl" >&2
    exit 1
fi
mkdir -p "$DEST"
echo "fetching $NAME from $REMOTE/prebuilt"
git -C "$ROOT" fetch --quiet "$REMOTE" prebuilt
git -C "$ROOT" show "FETCH_HEAD:$NAME" > "$DEST/$NAME.part"
HAVE="$(sha256sum "$DEST/$NAME.part" | cut -d' ' -f1)"
if [ "$HAVE" != "$WANT" ]; then
    echo "checksum mismatch: got $HAVE, expected $WANT (sim/prebuilt-sitl.sha256); not installed" >&2
    exit 1
fi
mv "$DEST/$NAME.part" "$DEST/$NAME"
chmod +x "$DEST/$NAME"
echo "OK: $DEST/$NAME"

CURRENT="$(cat "$ROOT"/firmware/patches/*.patch 2>/dev/null | sha256sum | cut -d' ' -f1)"
if [ "$CURRENT" != "$BUILT_WITH" ]; then
    echo "warning: firmware/patches changed since this binary was built; the sim runs the older patch set" >&2
fi
