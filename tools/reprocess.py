#!/usr/bin/env python3
"""
Re-build the point cloud of a saved scan with different lidar mount settings.

Every scan folder contains lidar_raw.bin: each lidar sample together with the phone pose at
that instant. So you can tune the lidar height (3 vs 4 cm), yaw, mirroring, FOV and ranges
*after* scanning and compare which cloud looks sharpest (thin, single-layer surfaces).

  python tools/reprocess.py scans/scan_20261219_130000 --height 4.0 --yaw 2 -o test.ply
  python tools/reprocess.py SCAN --sweep-height 2.5 5.0 0.5     # writes one PLY per height
"""
import argparse
import json
import os
import sys

import numpy as np

REC = np.dtype([("t", "<i8"), ("ang", "<f4"), ("dist", "<f4"), ("q", "<f4"),
                ("tx", "<f4"), ("ty", "<f4"), ("tz", "<f4"),
                ("qx", "<f4"), ("qy", "<f4"), ("qz", "<f4"), ("qw", "<f4")])


def quat_rotate(qx, qy, qz, qw, v):
    # v' = v + 2 * cross(q.xyz, cross(q.xyz, v) + w * v)
    q = np.stack([qx, qy, qz], axis=1)
    t = np.cross(q, v) + qw[:, None] * v
    return v + 2.0 * np.cross(q, t)


def tilt_matrix(pitch_deg, roll_deg):
    """Lidar mount tilt R = Rz(roll) @ Rx(pitch); pitch + = beam up, roll + = right side up (same as app)."""
    p, r = np.radians(pitch_deg), np.radians(roll_deg)
    rx = np.array([[1, 0, 0], [0, np.cos(p), -np.sin(p)], [0, np.sin(p), np.cos(p)]])
    rz = np.array([[np.cos(r), -np.sin(r), 0], [np.sin(r), np.cos(r), 0], [0, 0, 1]])
    return rz @ rx


def build(r, s, center=None):
    d = r["dist"]
    a = r["ang"].astype(np.float64)
    if s["mirror"]:
        a = -a
    a = (a + s["yawDeg"] + 180.0) % 360.0 - 180.0
    keep = (d > 0) & (d >= s["minRangeM"]) & (d <= s["maxRangeM"]) & (np.abs(a) <= s["fovDeg"] / 2)
    r, d, a = r[keep], d[keep], np.radians(a[keep])
    side, fwd = np.sin(a) * d, np.cos(a) * d
    ox, oy, oz = s["offsetXCm"] / 100, s["heightCm"] / 100, -s["offsetZCm"] / 100
    zero = np.zeros_like(side)
    local = np.stack([side, zero, -fwd], 1) if not s["vertical"] else np.stack([zero, side, -fwd], 1)
    local = local @ tilt_matrix(s.get("pitchDeg", 0), s.get("rollDeg", 0)).T + np.array([ox, oy, oz])
    world = quat_rotate(r["qx"], r["qy"], r["qz"], r["qw"], local) + np.stack([r["tx"], r["ty"], r["tz"]], axis=1)
    if center is not None:
        world = world[np.linalg.norm(world - center, axis=1) <= s["roiRadiusM"]]
    return world.astype(np.float32)


def write_ply(path, xyz):
    y = xyz[:, 1]
    h = (y - y.min()) / max(1e-6, float(np.ptp(y)))
    rgb = np.stack([255 * h, 255 * (1 - np.abs(2 * h - 1)), 255 * (1 - h)], axis=1).astype(np.uint8)
    v = np.empty(len(xyz), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")])
    v["x"], v["y"], v["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    v["r"], v["g"], v["b"] = rgb[:, 0], rgb[:, 1], rgb[:, 2]
    with open(path, "wb") as f:
        f.write((f"ply\nformat binary_little_endian 1.0\nelement vertex {len(v)}\n"
                 "property float x\nproperty float y\nproperty float z\n"
                 "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n").encode())
        f.write(v.tobytes())
    print(f"wrote {path}  ({len(v):,} points)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scan", help="scan folder (contains lidar_raw.bin and session.json)")
    ap.add_argument("-o", "--out", default=None)
    for k, h in [("height", "heightCm"), ("x", "offsetXCm"), ("z", "offsetZCm"), ("yaw", "yawDeg"), ("pitch", "pitchDeg"), ("roll", "rollDeg"),
                 ("fov", "fovDeg"), ("min", "minRangeM"), ("max", "maxRangeM"), ("roi", "roiRadiusM")]:
        ap.add_argument(f"--{k}", type=float, dest=h)
    ap.add_argument("--mirror", type=int, choices=[0, 1])
    ap.add_argument("--vertical", type=int, choices=[0, 1])
    ap.add_argument("--no-roi", action="store_true", help="keep points far from the center too")
    ap.add_argument("--sweep-height", nargs=3, type=float, metavar=("FROM", "TO", "STEP"))
    args = ap.parse_args()

    raw = os.path.join(args.scan, "lidar_raw.bin")
    if not os.path.exists(raw):
        sys.exit(f"{raw} not found")
    meta = {}
    if os.path.exists(os.path.join(args.scan, "session.json")):
        meta = json.load(open(os.path.join(args.scan, "session.json")))
    s = {"heightCm": 3.5, "offsetXCm": 0, "offsetZCm": 0, "yawDeg": 0, "mirror": False, "vertical": False,
         "fovDeg": 100, "minRangeM": 0.15, "maxRangeM": 4.0, "roiRadiusM": 3.0, "pitchDeg": 0.0, "rollDeg": 0.0}
    s.update({k: v for k, v in meta.get("settings", {}).items() if k in s})
    for k in list(s):
        v = getattr(args, k, None)
        if v is not None:
            s[k] = bool(v) if k in ("mirror", "vertical") else v
    center = None if args.no_roi or not meta.get("center") else np.array(meta["center"], dtype=np.float64)

    r = np.fromfile(raw, dtype=REC)
    print(f"{len(r):,} raw lidar samples; settings: {s}")
    if args.sweep_height:
        a, b, st = args.sweep_height
        for hcm in np.arange(a, b + 1e-9, st):
            s["heightCm"] = float(hcm)
            write_ply(os.path.join(args.scan, f"reprocess_h{hcm:.1f}cm.ply"), build(r, s, center))
    else:
        write_ply(args.out or os.path.join(args.scan, "reprocessed.ply"), build(r, s, center))


if __name__ == "__main__":
    main()
