#!/usr/bin/env python3
"""
Measure how the lidar sits on the phone (tilt) from a saved scan.

Idea: a table top or floor is flat and level. If the app's mount settings are right, every lidar
point on it lands at the same height. A tilted mount (lidar not exactly level with the phone)
smears it into a thick, sloping layer that changes as you move. This searches pitch / roll
(and optionally height) for the flattest surface around the object.

  python tools/calibrate.py                     # newest scan
  python tools/calibrate.py scans/scan_xxx --height
Then enter the printed values in the app: Settings -> Lidar tilt pitch / roll (and height).
Works best on a scan where the object stands on a large flat table or floor and you moved and
tilted the phone a bit.
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import reprocess as R  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def spread(r, s, center, rmin, rmax):
    X = R.build(r, s, None).astype(float) - center
    hd = np.linalg.norm(X[:, [0, 2]], axis=1)
    y = X[(hd > rmin) & (hd < rmax), 1]
    if len(y) < 200:
        return 1e9
    y = y[np.abs(y - np.median(y)) < 0.25]
    return float(np.median(np.abs(y - np.median(y))) * 1.4826 * 100)  # cm


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scan", nargs="?")
    ap.add_argument("--height", action="store_true", help="also fit the lidar height above the camera")
    ap.add_argument("--rmin", type=float, default=0.12, help="ignore points this close to the object centre (m)")
    ap.add_argument("--rmax", type=float, default=0.6, help="use surface points up to this distance (m)")
    a = ap.parse_args()
    scan = a.scan or os.path.dirname(sorted(glob.glob(os.path.join(ROOT, "scans", "scan_*", "lidar_raw.bin")))[-1])
    meta = json.load(open(os.path.join(scan, "session.json")))
    r = np.fromfile(os.path.join(scan, "lidar_raw.bin"), dtype=R.REC)
    keys = ["heightCm", "offsetXCm", "offsetZCm", "yawDeg", "mirror", "vertical", "fovDeg",
            "minRangeM", "maxRangeM", "roiRadiusM", "pitchDeg", "rollDeg"]
    s = {"pitchDeg": 0.0, "rollDeg": 0.0}
    s.update({k: meta["settings"][k] for k in keys if k in meta["settings"]})
    c = np.array(meta["center"]) if meta.get("center") else np.median(R.build(r, s), 0)
    print(f"{os.path.basename(scan)}: {len(r):,} lidar samples")
    f = lambda **kw: spread(r, {**s, **kw}, c, a.rmin, a.rmax)
    now = f()
    print(f"current settings (pitch {s['pitchDeg']}, roll {s['rollDeg']}, height {s['heightCm']} cm): "
          f"surface spread {now:.1f} cm")
    best = (now, s["pitchDeg"], s["rollDeg"], s["heightCm"])
    for step, span in ((4, 24), (1, 4), (0.25, 1)):
        p0, r0 = best[1], best[2]
        for p in np.arange(p0 - span, p0 + span + 1e-9, step):
            for q in np.arange(r0 - span, r0 + span + 1e-9, step):
                v = f(pitchDeg=p, rollDeg=q, heightCm=best[3])
                if v < best[0]:
                    best = (v, float(p), float(q), best[3])
    if a.height:
        for h in np.arange(0, 8.01, 0.5):
            v = f(pitchDeg=best[1], rollDeg=best[2], heightCm=h)
            if v < best[0]:
                best = (v, best[1], best[2], float(h))
    print(f"\nbest: pitch {best[1]:+.1f} deg, roll {best[2]:+.1f} deg, height {best[3]:.1f} cm"
          f"  -> surface spread {best[0]:.1f} cm  (was {now:.1f})")
    print("Enter these in the app: Settings -> 'Lidar tilt - pitch' / 'roll'"
          + (" / 'Lidar height above camera lens'" if a.height else ""))
    print(f"Re-fuse this scan with them:  python tools/reprocess.py {scan} --pitch {best[1]:.1f} --roll {best[2]:.1f}"
          + (f" --height {best[3]:.1f}" if a.height else ""))


if __name__ == "__main__":
    main()
