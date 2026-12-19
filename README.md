# Handheld LiDAR + Pixel 7 3D scanner

A handheld rig: an **RPLIDAR A1M8** (360° single-plane scanner, on the laptop's COM7) is mounted
on top of a **Pixel 7**, with the lidar's scan plane 3–4 cm above the camera lens (configurable).
ARCore tracks where the phone is (position + rotation) about 30 times a second. Every lidar beam
is placed in 3D using that pose plus the lidar's mounting offset. Points are coloured from the
camera image. The app shows the cloud live, over the camera view, and shows which sides of the
object you still need to scan.

```
 RPLIDAR A1 ──USB(CP210x, COM7)──► laptop: bridge/lidar_bridge.py ──TCP 5005──┐
                                                                               │  adb reverse (USB cable)
 Pixel 7: ARCore pose + camera ◄───────────────────────────────────────────────┘  or USB-tethering / Wi-Fi
   └─ LiDAR Scan 3D app: fuse → live AR point cloud + coverage ring → save PLY / JPEG keyframes / mp4
```

## 1. One-time setup (done already on this laptop)

* Toolchain (no admin rights): `tools/setup_toolchain.sh` installs JDK 17 to `%USERPROFILE%\android-dev`,
  the Android SDK to `%LOCALAPPDATA%\Android\Sdk`, and Gradle.
* Build + install the app on the phone (USB debugging on):
  `bash tools/build_and_install.sh`  (APK: `android/app/build/outputs/apk/debug/app-debug.apk`).
  The project also opens in Android Studio (`android/` folder).
* Python: `pip install pyserial numpy`.

> **adb note:** platform-tools 37 uses a libusb backend on Windows that does not see the Pixel
> on this PC. All scripts set `ADB_LIBUSB=0` (the classic WinUSB backend). Do the same if you call
> `adb` yourself: `set ADB_LIBUSB=0` (cmd) / `$env:ADB_LIBUSB='0'` (PowerShell).

## 2. Every scan

**Easiest: lidar straight into the phone.** Connect the lidar's USB adapter to the Pixel's USB-C port
(a USB-C OTG adapter, or a USB-C ↔ micro-USB data cable). No laptop is needed. Allow the USB permission
prompt; the HUD shows `LIDAR ✓ USB ~7.8 Hz`. A USB lidar is used automatically whenever one is plugged
in. Otherwise the app falls back to the laptop bridge below (USB adb or Wi-Fi). If the lidar won't spin
up from the phone's power, use a USB-C hub that has a power input.

**Via the laptop:**

1. Plug in the lidar and the phone. Double-click **`start_bridge.bat`** (or
   `python bridge/lidar_bridge.py`). It finds the lidar, starts the motor, and runs `adb reverse`.
2. Open **LiDAR Scan 3D** on the phone. The HUD should show `LIDAR ✓ ~7.5 Hz` and `AR ✓ tracking`.
   You'll see the **pink line**: the current lidar revolution, drawn in AR where it hits.
3. Tap **◎ Center**, then tap the middle of the car on screen (taps hit ARCore surfaces, or the
   pink lidar points). A coverage ring appears on the floor around it.
4. Press **● Scan** and walk slowly around the car:
   * Keep 1–2.5 m away (the A1 is most accurate inside ~3 m). Move the phone smoothly; a red
     **SLOW DOWN** appears above 0.6 m/s or 70°/s.
   * With the lidar flat on top of the phone, its plane is horizontal, so each revolution is one
     horizontal slice of the car. **Sweep the phone up and down** as you walk, so the slices
     stack into the full body.
   * The **coverage dial** (top right) is a top-down map with you as the white arrow at the
     bottom. Outer ring = phone held low (crouch to door height), middle = chest height,
     inner = high, looking down on the roof/bonnet. Each of the 24×3 sectors goes
     red → yellow → green as new surface is captured from that viewpoint. The same ring is
     drawn on the floor in AR.
   * **Cloud** hides the camera image so you can judge density and spot holes.
5. When the dial reaches ~95 % (or you're happy), press **Save**. Pause (**❚❚**) whenever you
   need to; **Clear** starts over.
6. Copy to the laptop: `python tools/pull_scans.py` → `scans/scan_YYYYMMDD_HHMMSS/`.
7. View it: `python tools/view_scan.py` opens the newest scan as an interactive 3D page in your browser
   (drag = orbit, scroll = zoom, colour by camera / height / camera-coloured only, crop to the object).
   `--png` also writes `preview/views.png` (top/front/side plots). For measuring and cleaning, open
   `cloud.ply` in the free [CloudCompare](https://www.cloudcompare.org) or [MeshLab](https://www.meshlab.net).

For a **toy / small model car**: Settings → *Object radius* 0.4 m, *Min range* 0.15 m,
*Voxel size* 2–3 mm, *Coverage target* 60. Note the A1's distance noise is about ±1 cm, so fine
detail will come from the photos, not the lidar.

## 3. What gets saved (per scan folder)

| file | content |
|---|---|
| `cloud.ply` | every fused lidar point, coloured from the camera (binary PLY: MeshLab, CloudCompare, Blender) |
| `cloud_voxels.ply` | one point per voxel (lighter) |
| `images/frame_*.jpg` + `transforms.json` | camera keyframes every ~8 cm / 8° with ARCore poses and intrinsics, in **nerfstudio / instant-ngp format**; `ply_file_path` points at the lidar cloud, so `ns-train splatfacto --data <scan>` gets a lidar-seeded Gaussian splat |
| `lidar_raw.bin` | every raw lidar sample + the phone pose at that instant (48-byte records, see `session.json`) |
| `session.json` | settings used, object center, coverage, point counts |
| `arcore_session.mp4` | optional (Settings → *Record ARCore video*): camera video + IMU recording |

## 4. Calibrating the mount (the 3–4 cm height and the others)

All of these are in the app's **⚙ Settings**, and apply live:

* **Lidar height above camera** – 3.5 cm default. Measure from the lens centre to the lidar's
  optical window centre.
* **Lidar yaw** – which lidar angle points where the camera looks. Point the rig at a door frame
  or box corner and adjust until the pink line sits on it in the camera view. (Slamtec: 0° is
  usually opposite the motor/cable side.)
* **Mirror** – if the pink line moves the wrong way when you turn, the lidar is upside-down:
  tick it.
* **Vertical** – tick if you mount the lidar on its side (scan plane vertical). Then you walk
  around the car and the slices are vertical.
* **Lidar angle window** – only beams within ±50° of straight ahead are used. This drops your
  own body and the beams that hit the phone/mount.
* **Lidar delay** – raise or lower (ms) if walls look doubled when you move quickly.

* **Lidar tilt – pitch / roll** – if the lidar isn't exactly level with the phone, flat surfaces come out
  as thick, sloping layers. This matters most when you look down at the object. Measure it from any scan
  of an object on a table or floor: `python tools/calibrate.py` (newest scan; add `--height` to fit the
  height too). Then enter the printed values. The first USB mount measured **pitch +17°, roll +0.5°**.
  Re-measure whenever you re-mount the lidar.

Fine-tune after a scan, without rescanning: re-fuse `lidar_raw.bin` with other settings and
compare which cloud has the thinnest, single-layer surfaces:

```
python tools/reprocess.py scans/scan_xxx --sweep-height 2.5 5.0 0.5   # one PLY per height
python tools/reprocess.py scans/scan_xxx --height 3.8 --yaw 2 -o tuned.ply
```

## 5. Troubleshooting

* **HUD says `LIDAR ✗ not connected`** – is the bridge window running? Does it log `adb reverse OK`?
* **adb shows the phone `offline` / not at all** (seen on this PC with Android 17): unplug and
  replug the USB cable, or toggle *Developer options → USB debugging* off and on. Accept the
  "Allow USB debugging" prompt. The bridge restarts adb on its own if the phone disappears.
* **Avoid adb completely:** on the phone enable *Settings → Network → Hotspot & tethering →
  USB tethering* (or use the same Wi-Fi). The bridge prints the laptop's IPs at start; enter
  the matching one as **Bridge host** in the app settings. Allow Python through the Windows
  firewall when Windows asks. Clock sync makes the extra network delay harmless.
* **`AR ✗`** – needs texture and light. ARCore cannot track a plain white wall or a dark garage.
  Move slowly when starting.
* Shiny/black car paint returns weak lidar echoes. Matte surfaces scan best.

## Code map

* `bridge/lidar_bridge.py` – RPLIDAR protocol, per-revolution timestamps, TCP server, clock-sync replies, adb reverse
* `android/app/src/main/java/com/lidarscan/app/`
  * `MainActivity.kt` – ARCore session, GL loop, HUD, settings dialog, center tap
  * `ScanEngine.kt` – lidar ↔ pose time alignment, fusion, voxel grid, coverage, export
  * `ScanSession.kt` – raw log, JPEG keyframes, transforms.json, camera colour sampling, PLY
  * `LidarClient.kt` – TCP client + NTP-style clock offset
  * `PoseHistory.kt` – timestamped pose buffer with interpolation
  * `render/Renderers.kt`, `CoverageView.kt` – camera background, point cloud, coverage ring and dial
* `tools/` – toolchain setup, build/install, pull scans, offline reprocessing
