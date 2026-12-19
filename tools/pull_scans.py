#!/usr/bin/env python3
"""Copy all scans from the phone (USB) into ./scans next to this repo."""
import os, subprocess, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "bridge"))
from lidar_bridge import find_adb

adb = find_adb() or sys.exit("adb not found")
dest = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "scans"))
os.makedirs(dest, exist_ok=True)
src = "/sdcard/Android/data/com.lidarscan.app/files/scans/."
print(f"pulling {src} -> {dest}")
sys.exit(subprocess.call([adb, "pull", src, dest]))
