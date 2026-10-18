"""Physics backend for ArduPilot SITL (JSON interface)."""
import os

from .. import ROOT


def sitl_binary():
    """ArduPlane SITL binary to run, or None: $ENSAVID_SITL_BIN, a local build, then the downloaded prebuilt one."""
    candidates = [os.environ.get("ENSAVID_SITL_BIN", ""),
                  os.path.join(ROOT, ".cache", "ardupilot", "build", "sitl", "bin", "arduplane")]
    prebuilt = os.path.join(ROOT, ".cache", "sitl-prebuilt")
    if os.path.isdir(prebuilt):
        candidates += sorted(os.path.join(prebuilt, f) for f in os.listdir(prebuilt) if f.startswith("arduplane-sitl-")
                             and not f.endswith((".sha256", ".info")))
    for path in candidates:
        if path and os.path.isfile(path) and os.access(path, os.X_OK):
            return path
    return None
