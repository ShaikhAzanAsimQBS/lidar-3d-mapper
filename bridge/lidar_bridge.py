#!/usr/bin/env python3
"""
RPLIDAR (A1/A2/C1 standard-scan protocol) -> phone bridge.

Reads the lidar on a serial port, groups samples per revolution, timestamps each
revolution with this PC's high-resolution clock and streams it over TCP to the
LidarScan3D Android app. With the phone on USB (USB debugging on), the script
runs `adb reverse tcp:PORT tcp:PORT` so the app can simply connect to 127.0.0.1.

Wire format (little endian), every message:  u32 length | u8 type | payload
  length counts the type byte + payload.
  bridge -> phone
    1 SCAN : i64 t_start_ns, i64 t_end_ns, u16 n, n * (u16 angle_q6, u16 dist_q2, u8 quality)
             angle_deg = angle_q6 / 64, dist_mm = dist_q2 / 4   (raw RPLIDAR units)
    2 PONG : i64 phone_ns (echoed), i64 bridge_ns
    3 INFO : utf-8 JSON
  phone -> bridge
    0x10 PING  : i64 phone_ns
    0x11 MOTOR : u8 on(1)/off(0)

Usage:  python lidar_bridge.py [--port COM7] [--tcp 5005] [--no-adb]
"""
import argparse
import json
import os
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial missing:  python -m pip install pyserial")

T_SCAN, T_PONG, T_INFO, T_PING, T_MOTOR = 1, 2, 3, 0x10, 0x11
MODELS = {0x18: "RPLIDAR A1M8", 0x28: "RPLIDAR A2", 0x41: "RPLIDAR C1", 0x61: "RPLIDAR S2"}


def now_ns():
    # perf_counter is QueryPerformanceCounter on Windows: system wide, ~100 ns resolution
    return time.perf_counter_ns()


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


# ----------------------------------------------------------------------------- lidar
class RPLidar:
    def __init__(self, port, baud):
        self.s = serial.Serial(port, baud, timeout=0.3)
        self.port = port

    def motor(self, on):
        # USB adapter boards of A1/A2 drive the motor enable from DTR (low = spin)
        self.s.dtr = not on

    def _cmd(self, c):
        self.s.write(bytes([0xA5, c]))

    def _descriptor(self):
        d = self.s.read(7)
        if len(d) != 7 or d[0] != 0xA5 or d[1] != 0x5A:
            raise IOError(f"bad response descriptor {d.hex(' ')}")
        return d

    def info(self):
        self.s.reset_input_buffer()
        self._cmd(0x50)
        self._descriptor()
        p = self.s.read(20)
        if len(p) != 20:
            raise IOError("short info response")
        return {
            "model": MODELS.get(p[0], f"RPLIDAR model 0x{p[0]:02x}"),
            "firmware": f"{p[2]}.{p[1]:02d}",
            "hardware": p[3],
            "serial": p[4:].hex().upper(),
        }

    def health(self):
        self.s.reset_input_buffer()
        self._cmd(0x52)
        self._descriptor()
        p = self.s.read(3)
        return p[0] if p else -1

    def start_scan(self):
        self.motor(True)
        time.sleep(1.0)  # let the motor reach speed
        self.s.reset_input_buffer()
        self._cmd(0x20)
        self._descriptor()

    def stop(self):
        try:
            self._cmd(0x25)
            time.sleep(0.05)
            self.motor(False)
            self.s.close()
        except Exception:
            pass


# ----------------------------------------------------------------------------- server
class Hub:
    def __init__(self):
        self.clients = []
        self.lock = threading.Lock()
        self.info = {}
        self.motor_request = None

    def frame(self, typ, payload):
        return struct.pack("<IB", len(payload) + 1, typ) + payload

    def send_all(self, data):
        with self.lock:
            dead = []
            for c in self.clients:
                try:
                    c.sendall(data)
                except OSError:
                    dead.append(c)
            for c in dead:
                self.clients.remove(c)
                try:
                    c.close()
                except OSError:
                    pass
                log("phone disconnected")

    def add(self, c):
        with self.lock:
            self.clients.append(c)

    def count(self):
        with self.lock:
            return len(self.clients)


def recv_exact(c, n):
    b = bytearray()
    while len(b) < n:
        chunk = c.recv(n - len(b))
        if not chunk:
            raise ConnectionError
        b += chunk
    return bytes(b)


def client_reader(hub, c):
    try:
        while True:
            length, typ = struct.unpack("<IB", recv_exact(c, 5))
            payload = recv_exact(c, length - 1) if length > 1 else b""
            if typ == T_PING:
                (phone_ns,) = struct.unpack("<q", payload[:8])
                msg = hub.frame(T_PONG, struct.pack("<qq", phone_ns, now_ns()))
                with hub.lock:
                    c.sendall(msg)
            elif typ == T_MOTOR and payload:
                hub.motor_request = bool(payload[0])
    except (OSError, ConnectionError, struct.error):
        pass


def server_thread(hub, port):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", port))
    srv.listen(4)
    log(f"TCP server listening on port {port}")
    while True:
        c, addr = srv.accept()
        c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            c.sendall(hub.frame(T_INFO, json.dumps(hub.info).encode()))
        except OSError:
            continue
        hub.add(c)
        log(f"phone connected from {addr[0]}")
        threading.Thread(target=client_reader, args=(hub, c), daemon=True).start()


# ----------------------------------------------------------------------------- adb
# platform-tools 37 defaults to its libusb backend on Windows, which doesn't see the Pixel on
# this PC; the classic AdbWinApi backend does.
if os.name == "nt":
    os.environ.setdefault("ADB_LIBUSB", "0")


def find_adb():
    a = shutil.which("adb")
    if a:
        return a
    for base in (os.environ.get("ANDROID_HOME"), os.environ.get("ANDROID_SDK_ROOT"),
                 os.path.join(os.environ.get("LOCALAPPDATA", ""), "Android", "Sdk")):
        if base:
            cand = os.path.join(base, "platform-tools", "adb.exe" if os.name == "nt" else "adb")
            if os.path.exists(cand):
                return cand
    return None


def adb_thread(port, state):
    adb = find_adb()
    if not adb:
        log("adb not found - phone must reach this PC over Wi-Fi (set the PC's IP in app settings)")
        state["adb"] = "no adb"
        return
    flags = subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0
    last = None
    missing_since = None
    last_restart = 0.0
    restarts = 0
    while True:
        try:
            out = subprocess.run([adb, "devices"], capture_output=True, text=True, timeout=5, creationflags=flags).stdout
            devs = [l.split()[0] for l in out.splitlines()[1:] if l.strip().endswith("device")]
            if not devs:
                st = "no phone on USB"
                missing_since = missing_since or time.time()
                # adb on Windows sometimes loses a phone that is still plugged in: restart it
                if time.time() - missing_since > 8 and time.time() - last_restart > 30 and restarts < 3:
                    restarts += 1
                    log(f"restarting adb server to find the phone again ({restarts}/3)")
                    subprocess.run([adb, "kill-server"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=10, creationflags=flags)
                    subprocess.run([adb, "start-server"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=20, creationflags=flags)
                    last_restart = time.time()
                    if restarts == 3:
                        log("phone still missing: replug the USB cable / toggle USB debugging, "
                            "or use USB tethering or Wi-Fi (see README)")
            else:
                missing_since = None
                restarts = 0
                rl = subprocess.run([adb, "reverse", "--list"], capture_output=True, text=True, timeout=5, creationflags=flags).stdout
                if f"tcp:{port}" not in rl:
                    subprocess.run([adb, "reverse", f"tcp:{port}", f"tcp:{port}"], capture_output=True, timeout=5, creationflags=flags)
                st = f"adb reverse OK ({devs[0]})"
            if st != last:
                log(st)
                last = st
            state["adb"] = st
        except Exception as e:  # adb hiccups are not fatal
            state["adb"] = f"adb error {e}"
        time.sleep(3)


# ----------------------------------------------------------------------------- main loop
def autodetect_port():
    ports = list(list_ports.comports())
    for p in ports:
        if p.vid == 0x10C4 and p.pid == 0xEA60:  # CP210x used by Slamtec adapters
            return p.device
    for p in ports:
        if "bluetooth" not in (p.description or "").lower():
            return p.device
    return None


def run_lidar(args, hub, state):
    lid = RPLidar(args.port, args.baud)
    try:
        # a previous run may have left the lidar streaming: stop it and drain the buffer
        lid._cmd(0x25)
        time.sleep(0.1)
        lid.s.reset_input_buffer()
        lid.motor(False)
        time.sleep(0.1)
        hub.info = lid.info()
        hub.info["health"] = lid.health()
        hub.info["port"] = args.port
        log(f"{hub.info['model']} fw {hub.info['firmware']} hw {hub.info['hardware']} health {hub.info['health']}")
        hub.send_all(hub.frame(T_INFO, json.dumps(hub.info).encode()))
        lid.start_scan()
        log("scanning")
        buf = bytearray()
        angles, dists, quals = [], [], []
        rev_t_prev = None
        motor_on = True
        stat_t, stat_revs, stat_samples = time.time(), 0, 0
        while True:
            if hub.motor_request is not None and hub.motor_request != motor_on:
                motor_on = hub.motor_request
                lid.motor(motor_on)
                log("motor", "on" if motor_on else "off")
            chunk = lid.s.read(max(5, lid.s.in_waiting))
            t_arrive = now_ns()
            if not chunk:
                continue
            buf += chunk
            i = 0
            n = len(buf)
            while i + 5 <= n:
                b0, b1 = buf[i], buf[i + 1]
                start = b0 & 1
                if start == ((b0 >> 1) & 1) or not (b1 & 1):
                    i += 1  # resync
                    continue
                if start and angles:
                    t_end = t_arrive
                    t_start = rev_t_prev if rev_t_prev else t_end - 180_000_000
                    if t_end - t_start > 1_000_000_000:  # stalled, guess one revolution
                        t_start = t_end - 180_000_000
                    m = len(angles)
                    body = struct.pack("<qqH", t_start, t_end, m)
                    body += b"".join(struct.pack("<HHB", a, d, q) for a, d, q in zip(angles, dists, quals))
                    hub.send_all(hub.frame(T_SCAN, body))
                    stat_revs += 1
                    stat_samples += m
                    rev_t_prev = t_end
                    angles, dists, quals = [], [], []
                angles.append((b1 >> 1) | (buf[i + 2] << 7))
                dists.append(buf[i + 3] | (buf[i + 4] << 8))
                quals.append(b0 >> 2)
                i += 5
            del buf[:i]
            if time.time() - stat_t >= 2.0:
                dt = time.time() - stat_t
                log(f"{stat_revs / dt:4.1f} rev/s  {stat_samples / dt:5.0f} samples/s  phones: {hub.count()}  {state.get('adb', '')}")
                stat_t, stat_revs, stat_samples = time.time(), 0, 0
    finally:
        lid.stop()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port (default: auto-detect CP210x)")
    ap.add_argument("--baud", type=int, default=115200, help="115200 for A1/A2M8, 460800 for C1/S2")
    ap.add_argument("--tcp", type=int, default=5005)
    ap.add_argument("--no-adb", action="store_true", help="don't run adb reverse")
    args = ap.parse_args()
    args.port = args.port or autodetect_port()
    if not args.port:
        sys.exit("No serial port found. Plug in the lidar or pass --port COMx")

    hub, state = Hub(), {}
    threading.Thread(target=server_thread, args=(hub, args.tcp), daemon=True).start()
    if not args.no_adb:
        threading.Thread(target=adb_thread, args=(args.tcp, state), daemon=True).start()

    log(f"lidar on {args.port} @ {args.baud}  (Ctrl+C to quit)")
    ips = sorted({a[4][0] for a in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)})
    log("for USB-tethering / Wi-Fi instead of adb, set the app's Bridge host to one of: " + ", ".join(ips))
    while True:
        try:
            run_lidar(args, hub, state)
        except KeyboardInterrupt:
            log("bye")
            return
        except Exception as e:
            log(f"lidar error: {e} - retrying in 2 s")
            time.sleep(2)


if __name__ == "__main__":
    main()
