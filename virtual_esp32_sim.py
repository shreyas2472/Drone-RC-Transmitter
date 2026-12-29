#!/usr/bin/env python3
"""
Virtual ESP32 + ESP32-CAM + INMP441 Audio Simulator for DroneRC
---------------------------------------------------------------
Emulates the full DroneRC hardware stack on your PC with zero ESP32 needed:
  - UDP 4210       : Exact 28-byte binary RC control + telemetry (with CRC)
  - UDP 4211       : Voice-filtered 16 kHz PCM audio (DISARMED ONLY)
                     Supports:
                       * 'tone'  - soft 660 Hz voice-band modulated test pulse
                       * 'mic'   - REAL PC microphone via 300-3400 Hz biquad filter
                       * 'mute'  - silence
  - HTTP 8088 /    : Live dark cockpit dashboard + video preview + audio meter
  - HTTP 8088 /stream : Real-time animated FPV MJPEG stream (matches ESP32-CAM!)
                        Horizon, pitch ladder, yaw compass, battery, GPS, arm state

Run:
    python virtual_esp32_sim.py
"""

import http.server
import io
import json
import math
import socket
import struct
import threading
import time
from urllib.parse import urlparse

import numpy as np
from PIL import Image, ImageDraw

try:
    import sounddevice as sd
    HAS_SD = True
except Exception:
    HAS_SD = False

try:
    import cv2
    HAS_CV2 = True
except Exception:
    HAS_CV2 = False

UDP_CTRL_PORT = 4210
UDP_AUDIO_PORT = 4211
HTTP_PORT = 8088

IBUS_TIMEOUT_S = 0.300
RESUME_WINDOW_S = 3.000
THROTTLE_ZERO_MAX = 1020
ARM_ON_MIN = 1800
ARM_OFF_MAX = 1200

HOME_LAT = 12.9715987
HOME_LON = 77.5945627

MIC_SR = 16000
MIC_CHUNK = 160  # 10 ms mono 16-bit PCM

PART_BOUNDARY = b"frame"


def calc_crc(data: bytes) -> int:
    return (0xFFFF - sum(data)) & 0xFFFF


def estimate_lipo_pct(mv: float) -> int:
    if mv < 5000:
        return 0
    cells = 6 if mv > 21500 else 5 if mv > 17200 else 4 if mv > 13000 else 3 if mv > 8800 else 2
    cell_v = (mv / 1000.0) / cells
    if cell_v >= 4.20:
        return 100
    if cell_v <= 3.30:
        return 0
    if cell_v >= 3.85:
        return int(60 + (cell_v - 3.85) / 0.35 * 40)
    if cell_v >= 3.65:
        return int(20 + (cell_v - 3.65) / 0.20 * 40)
    return int((cell_v - 3.30) / 0.35 * 20)


def haversine_m(lat1, lon1, lat2, lon2) -> int:
    r = 6371000.0
    dlat = math.radians(lat2 - lat1)
    dlon = math.radians(lon2 - lon1)
    a = (math.sin(dlat / 2) ** 2 +
         math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) *
         math.sin(dlon / 2) ** 2)
    return int(r * 2 * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a))))


class Biquad:
    """2nd-order IIR filter matching DroneRC_ESP32.ino voice bandpass (300-3400 Hz)."""
    def __init__(self, f0: float, fs: float, mode: str, q: float = 0.7071):
        w0 = 2.0 * math.pi * f0 / fs
        alpha = math.sin(w0) / (2.0 * q)
        cosw = math.cos(w0)
        a0 = 1.0 + alpha
        if mode == "hpf":
            self.b0 = ((1.0 + cosw) * 0.5) / a0
            self.b1 = (-(1.0 + cosw)) / a0
            self.b2 = ((1.0 + cosw) * 0.5) / a0
        else:  # lpf
            self.b0 = ((1.0 - cosw) * 0.5) / a0
            self.b1 = (1.0 - cosw) / a0
            self.b2 = ((1.0 - cosw) * 0.5) / a0
        self.a1 = (-2.0 * cosw) / a0
        self.a2 = (1.0 - alpha) / a0
        self.z1 = 0.0
        self.z2 = 0.0

    def process_block(self, samples: np.ndarray) -> np.ndarray:
        out = np.empty_like(samples)
        b0, b1, b2, a1, a2 = self.b0, self.b1, self.b2, self.a1, self.a2
        z1, z2 = self.z1, self.z2
        for i, x in enumerate(samples):
            y = b0 * x + z1
            z1 = b1 * x - a1 * y + z2
            z2 = b2 * x - a2 * y
            out[i] = y
        self.z1, self.z2 = z1, z2
        return out


class SimState:
    def __init__(self):
        self.lock = threading.Lock()
        self.ch = [1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000, 1000, 1000]
        self.armed = False
        self.locked = True
        self.ibus_active = False
        self.mic_requested = False
        self.mic_active = False
        self.mic_mode = "mic" if HAS_SD else "tone"  # tone | mic | mute
        self.mic_level = 0
        self.cam_mode = "webcam" if HAS_CV2 else "horizon"  # webcam | horizon
        self.webcam_ok = False
        self.latest_cam_rgb = None
        self.active_stream_clients = 0
        self.force_mic_preview = False
        self.last_pkt_t = 0.0
        self.failsafe_start_t = 0.0
        self.client_addr = None
        self.pkt_count = 0
        self.yaw_heading = 0.0

        # Fault injection
        self.drop_until_t = 0.0
        self.vbat_mv = 12450.0
        self.low_bat_override = False

        # Simulated GPS flight
        self.gps_fix = True
        self.gps_sats = 11
        self.home_set = True
        self.home_lat = HOME_LAT
        self.home_lon = HOME_LON
        self.lat = HOME_LAT
        self.lon = HOME_LON
        self.dist_m = 0

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            age_ms = int((now - self.last_pkt_t) * 1000) if self.last_pkt_t > 0 else 99999
            return {
                "ch": list(self.ch),
                "armed": self.armed,
                "locked": self.locked,
                "ibusActive": self.ibus_active,
                "micActive": self.mic_active,
                "micMode": self.mic_mode,
                "micLevel": self.mic_level,
                "hasPcMic": HAS_SD,
                "camMode": self.cam_mode,
                "hasWebcam": HAS_CV2,
                "webcamOk": self.webcam_ok,
                "streamClients": self.active_stream_clients,
                "resumeWindow": self.armed and self.failsafe_start_t > 0,
                "dropActive": now < self.drop_until_t,
                "rxAgeMs": age_ms,
                "pktCount": self.pkt_count,
                "vbatV": round(self.vbat_mv / 1000.0, 2),
                "vbatPct": estimate_lipo_pct(self.vbat_mv),
                "gpsSats": self.gps_sats,
                "lat": round(self.lat, 6),
                "lon": round(self.lon, 6),
                "distM": self.dist_m,
                "heading": round(self.yaw_heading, 1),
                "client": f"{self.client_addr[0]}:{self.client_addr[1]}" if self.client_addr else "Waiting…",
            }


SIM = SimState()


def webcam_loop():
    """On-demand laptop webcam capture: ON only while a /stream client is connected."""
    cap = None
    while True:
        with SIM.lock:
            want = HAS_CV2 and (SIM.cam_mode == "webcam") and (SIM.active_stream_clients > 0)
        if not want:
            if cap is not None:
                try:
                    cap.release()
                except Exception:
                    pass
                cap = None
            with SIM.lock:
                SIM.webcam_ok = False
                SIM.latest_cam_rgb = None
            time.sleep(0.2)
            continue

        if cap is None:
            try:
                cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)
                if not cap.isOpened():
                    cap.release()
                    cap = cv2.VideoCapture(0)
                if cap.isOpened():
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            except Exception:
                cap = None

        if cap is None or not cap.isOpened():
            with SIM.lock:
                SIM.webcam_ok = False
                SIM.latest_cam_rgb = None
            time.sleep(0.6)
            continue

        ok, frame = cap.read()
        if not ok or frame is None:
            with SIM.lock:
                SIM.webcam_ok = False
            time.sleep(0.05)
            continue

        frame = cv2.resize(frame, (480, 300))
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        with SIM.lock:
            SIM.latest_cam_rgb = rgb
            SIM.webcam_ok = True
        time.sleep(0.03)


def render_fpv_jpeg() -> bytes:
    """Renders a 480x300 FPV frame from laptop webcam (if active) or synthetic horizon."""
    w, h = 480, 300
    snap = SIM.snapshot()
    ch = snap["ch"]
    roll_norm = (ch[0] - 1500) / 500.0   # -1..1
    pitch_norm = (ch[1] - 1500) / 500.0  # -1..1
    thr_pct = max(0, min(100, int((ch[2] - 1000) / 10)))
    armed = snap["armed"]
    locked = snap["locked"]
    drop = snap["dropActive"]
    heading = snap["heading"]

    with SIM.lock:
        cam_rgb = SIM.latest_cam_rgb if (SIM.cam_mode == "webcam" and SIM.webcam_ok and SIM.latest_cam_rgb is not None) else None

    if cam_rgb is not None:
        img = Image.fromarray(cam_rgb)
        draw = ImageDraw.Draw(img)
    else:
        roll_rad = math.radians(-roll_norm * 32.0)
        pitch_px = pitch_norm * 78.0
        cx, cy = w / 2.0, h / 2.0 + pitch_px

        img = Image.new("RGB", (w, h), (10, 22, 42))
        draw = ImageDraw.Draw(img)

        # Horizon polygon (ground half)
        cos_r, sin_r = math.cos(roll_rad), math.sin(roll_rad)
        span = 600
        x1, y1 = cx - cos_r * span, cy - sin_r * span
        x2, y2 = cx + cos_r * span, cy + sin_r * span
        nx, ny = -sin_r, cos_r
        ground = [
            (x1, y1),
            (x2, y2),
            (x2 + nx * span, y2 + ny * span),
            (x1 + nx * span, y1 + ny * span),
        ]
        draw.polygon(ground, fill=(14, 30, 24))
        draw.line([(x1, y1), (x2, y2)], fill=(34, 211, 238), width=2)

        t_phase = (time.monotonic() * (1.2 + thr_pct * 0.04)) % 1.0 if (armed and thr_pct > 15) else 0.0
        for k in range(1, 5):
            d = (k - t_phase) * 28.0
            lx1, ly1 = cx - cos_r * (140 + d * 1.4) + nx * d, cy - sin_r * (140 + d * 1.4) + ny * d
            lx2, ly2 = cx + cos_r * (140 + d * 1.4) + nx * d, cy + sin_r * (140 + d * 1.4) + ny * d
            draw.line([(lx1, ly1), (lx2, ly2)], fill=(20, 62, 52), width=1)

        for deg in (-20, -10, 10, 20):
            off = deg * 2.2
            px1, py1 = cx - cos_r * 38 - nx * off, cy - sin_r * 38 - ny * off
            px2, py2 = cx + cos_r * 38 - nx * off, cy + sin_r * 38 - ny * off
            draw.line([(px1, py1), (px2, py2)], fill=(120, 185, 220), width=1)

    # Center crosshair (changes color with safety state)
    col = (239, 68, 68) if drop else (16, 185, 129) if armed else (245, 158, 11) if locked else (34, 211, 238)
    mx, my = w // 2, h // 2
    draw.ellipse((mx - 10, my - 10, mx + 10, my + 10), outline=col, width=2)
    draw.line((mx - 26, my, mx - 12, my), fill=col, width=2)
    draw.line((mx + 12, my, mx + 26, my), fill=col, width=2)
    draw.line((mx, my - 18, mx, my - 11), fill=col, width=2)

    # Left throttle bar
    draw.rectangle((14, 60, 26, 230), outline=(90, 130, 165), width=1)
    fill_h = int(168 * thr_pct / 100.0)
    if fill_h > 0:
        draw.rectangle((16, 228 - fill_h, 24, 228), fill=col)
    draw.text((10, 236), f"T{thr_pct:02d}%", fill=(200, 230, 255))

    # Top OSD bar
    draw.rectangle((0, 0, w, 24), fill=(4, 8, 15))
    state_str = "NO SIGNAL" if drop else "ARMED" if armed else "LOCKED" if locked else "READY"
    draw.text((10, 7), f"CAM LIVE · {state_str}", fill=col)
    draw.text((195, 7), f"HDG {int(heading) % 360:03d}°", fill=(220, 238, 255))
    draw.text((345, 7), f"{snap['vbatV']:.1f}V ({snap['vbatPct']}%)", fill=(16, 185, 129) if snap["vbatPct"] > 25 else (239, 68, 68))

    # Bottom OSD bar
    draw.rectangle((0, h - 24, w, h), fill=(4, 8, 15))
    draw.text((10, h - 17), f"GPS {snap['gpsSats']}SAT · DIST {snap['distM']}m", fill=(180, 210, 240))
    mic_txt = "MIC ON" if snap["micActive"] else "MIC OFF"
    draw.text((285, h - 17), f"{mic_txt} · {time.strftime('%H:%M:%S')}", fill=(16, 185, 129) if snap["micActive"] else (130, 155, 180))

    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=70)
    return buf.getvalue()


def udp_server():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", UDP_CTRL_PORT))
    sock.settimeout(0.05)

    while True:
        try:
            data, addr = sock.recvfrom(128)
        except socket.timeout:
            continue
        except Exception:
            continue

        if len(data) != 28 or data[0] != 0xAA or data[1] != 0x55:
            continue
        if struct.unpack_from("<H", data, 26)[0] != calc_crc(data[:26]):
            continue

        now = time.monotonic()
        with SIM.lock:
            if now < SIM.drop_until_t:
                continue

            cmd_flags = data[2]
            seq = data[3]
            echo_tx_ms = struct.unpack_from("<H", data, 4)[0]
            incoming = [max(1000, min(2000, v)) for v in struct.unpack_from("<10H", data, 6)]

            SIM.client_addr = addr
            SIM.pkt_count += 1

            arm_cmd = ((cmd_flags & 0x01) != 0) and (incoming[4] >= ARM_ON_MIN)
            arm_off = ((cmd_flags & 0x01) == 0) and (incoming[4] <= ARM_OFF_MAX)
            thr_zero = incoming[2] <= THROTTLE_ZERO_MAX
            SIM.mic_requested = (cmd_flags & 0x02) != 0

            if (cmd_flags & 0x04) != 0 and SIM.gps_fix:
                SIM.home_lat = SIM.lat
                SIM.home_lon = SIM.lon
                SIM.home_set = True
                SIM.dist_m = 0

            if SIM.armed and SIM.failsafe_start_t > 0:
                if now - SIM.failsafe_start_t <= RESUME_WINDOW_S:
                    SIM.failsafe_start_t = 0.0
                else:
                    SIM.armed = False
                    SIM.locked = True
                    SIM.failsafe_start_t = 0.0

            if SIM.locked:
                if thr_zero and arm_off:
                    SIM.locked = False
            elif not SIM.armed and arm_cmd:
                if thr_zero:
                    SIM.armed = True
                else:
                    SIM.locked = True
            elif SIM.armed and not arm_cmd:
                SIM.armed = False

            SIM.ch = incoming
            SIM.last_pkt_t = now
            SIM.ibus_active = True

            flags = 0
            if SIM.armed:
                flags |= 0x01
            if SIM.ibus_active:
                flags |= 0x02
            if SIM.locked:
                flags |= 0x04
            if SIM.gps_fix:
                flags |= 0x08
            if SIM.home_set:
                flags |= 0x10
            if SIM.mic_active:
                flags |= 0x20
            if SIM.armed and SIM.failsafe_start_t > 0:
                flags |= 0x40

            pkt = bytearray(28)
            pkt[0] = 0x55
            pkt[1] = 0xAA
            pkt[2] = seq
            pkt[3] = flags
            struct.pack_into("<H", pkt, 4, echo_tx_ms)
            struct.pack_into("<H", pkt, 6, int(max(0, min(65535, SIM.vbat_mv))))
            pkt[8] = estimate_lipo_pct(SIM.vbat_mv)
            pkt[9] = SIM.gps_sats
            struct.pack_into("<i", pkt, 10, int(SIM.lat * 1e7))
            struct.pack_into("<i", pkt, 14, int(SIM.lon * 1e7))
            struct.pack_into("<I", pkt, 18, SIM.dist_m)
            struct.pack_into("<H", pkt, 22, 0)
            struct.pack_into("<H", pkt, 24, 0)
            struct.pack_into("<H", pkt, 26, calc_crc(bytes(pkt[:26])))
            sock.sendto(pkt, addr)


def physics_loop():
    dt = 0.05
    t0 = time.monotonic()
    while True:
        time.sleep(dt)
        now = time.monotonic()
        with SIM.lock:
            link_ok = SIM.last_pkt_t > 0 and (now - SIM.last_pkt_t) <= IBUS_TIMEOUT_S
            if not link_ok:
                SIM.ibus_active = False
                if SIM.armed and SIM.failsafe_start_t == 0:
                    SIM.failsafe_start_t = now
                if SIM.armed and (now - SIM.failsafe_start_t > RESUME_WINDOW_S):
                    SIM.armed = False
                    SIM.locked = True
                    SIM.failsafe_start_t = 0.0
                    SIM.ch[2] = 1000
                    SIM.ch[4] = 1000

            yaw_rate = (SIM.ch[3] - 1500) / 500.0 * 90.0  # deg/s
            SIM.yaw_heading = (SIM.yaw_heading + yaw_rate * dt) % 360.0

            if not SIM.low_bat_override:
                if SIM.armed:
                    thr = (SIM.ch[2] - 1000) / 1000.0
                    SIM.vbat_mv = max(10000.0, SIM.vbat_mv - (0.8 + thr * 6.0) * dt)
                else:
                    SIM.vbat_mv = min(12450.0, SIM.vbat_mv + 0.4 * dt)

            if SIM.armed and link_ok and SIM.ch[2] > 1200:
                roll = (SIM.ch[0] - 1500) / 500.0
                pitch = (SIM.ch[1] - 1500) / 500.0
                SIM.lat += pitch * 0.0000036
                SIM.lon += roll * 0.0000036
                if abs(roll) < 0.05 and abs(pitch) < 0.05:
                    ang = (now - t0) * 0.5
                    SIM.lat += math.sin(ang) * 0.0000006
                    SIM.lon += math.cos(ang) * 0.0000006
                SIM.dist_m = haversine_m(SIM.home_lat, SIM.home_lon, SIM.lat, SIM.lon)
            elif SIM.ch[7] >= 1800 and SIM.armed and link_ok:
                SIM.lat += (SIM.home_lat - SIM.lat) * 0.05
                SIM.lon += (SIM.home_lon - SIM.lon) * 0.05
                SIM.dist_m = haversine_m(SIM.home_lat, SIM.home_lon, SIM.lat, SIM.lon)


def audio_loop():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    hpf = Biquad(300.0, MIC_SR, "hpf")
    lpf = Biquad(3400.0, MIC_SR, "lpf")
    seq = 0
    phase = 0.0
    mic_stream = None

    def close_pc_mic():
        nonlocal mic_stream
        if mic_stream is not None:
            try:
                mic_stream.stop()
                mic_stream.close()
            except Exception:
                pass
            mic_stream = None
        hpf.z1 = hpf.z2 = 0.0
        lpf.z1 = lpf.z2 = 0.0

    while True:
        with SIM.lock:
            now = time.monotonic()
            phone_allowed = (
                SIM.client_addr is not None
                and SIM.mic_requested
                and not SIM.armed
                and not SIM.locked
                and (now - SIM.last_pkt_t <= IBUS_TIMEOUT_S)
            )
            mode = SIM.mic_mode
            target = (SIM.client_addr[0], UDP_AUDIO_PORT) if (phone_allowed and mode != "mute") else None
            SIM.mic_active = bool(target)

        if not target:
            close_pc_mic()
            with SIM.lock:
                SIM.mic_level = 0
            time.sleep(0.025)
            continue

        if mode == "mic" and HAS_SD:
            try:
                if mic_stream is None:
                    mic_stream = sd.InputStream(samplerate=MIC_SR, channels=1, dtype="float32", blocksize=MIC_CHUNK)
                    mic_stream.start()
                raw_chunk, _ = mic_stream.read(MIC_CHUNK)
                x = raw_chunk[:, 0] * 32767.0
                y = lpf.process_block(hpf.process_block(x)) * 2.5
                y = np.clip(y, -32768.0, 32767.0).astype(np.int16)
            except Exception:
                close_pc_mic()
                y = np.zeros(MIC_CHUNK, dtype=np.int16)
        else:
            close_pc_mic()
            # Voice-band melodic test tone (440 / 660 / 880 Hz gentle cadence)
            t_now = time.monotonic()
            freq = 520.0 if int(t_now * 2) % 3 == 0 else 660.0 if int(t_now * 2) % 3 == 1 else 780.0
            mod = 0.45 + 0.55 * math.sin(t_now * 5.0)
            arr = np.empty(MIC_CHUNK, dtype=np.float32)
            for i in range(MIC_CHUNK):
                arr[i] = math.sin(phase) * 5800.0 * mod
                phase += 2.0 * math.pi * freq / MIC_SR
            y = np.clip(lpf.process_block(hpf.process_block(arr)), -32768.0, 32767.0).astype(np.int16)
            time.sleep(0.009)

        rms = float(np.sqrt(np.mean(y.astype(np.float32) ** 2))) / 32768.0
        level = int(min(100.0, rms * 340.0))
        with SIM.lock:
            SIM.mic_level = level

        pkt = bytearray(4 + MIC_CHUNK * 2)
        pkt[0] = 0xA1
        pkt[1] = 0x5E
        pkt[2] = seq & 0xFF
        pkt[3] = level
        seq = (seq + 1) & 0xFF
        pkt[4:] = y.tobytes()
        try:
            sock.sendto(pkt, target)
        except Exception:
            pass


DASH_HTML = """<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<title>DroneRC Virtual ESP32 + CAM + Audio</title>
<style>
  body { background:#05080f; color:#e6eef9; font-family:system-ui,sans-serif; margin:0; padding:16px; }
  h1 { margin:0 0 4px; font-size:20px; color:#22d3ee; letter-spacing:1px; }
  .sub { color:#7c92ae; font-size:12px; margin-bottom:12px; }
  .grid { display:grid; grid-template-columns:repeat(auto-fit,minmax(300px,1fr)); gap:12px; }
  .card { background:#0b121e; border:1px solid rgba(56,189,248,.22); border-radius:12px; padding:12px 14px; }
  .row { display:flex; justify-content:space-between; margin:5px 0; font-size:13px; }
  .val { font-weight:700; color:#67e8f9; font-variant-numeric:tabular-nums; }
  .ch { display:grid; grid-template-columns:56px 1fr 44px; align-items:center; gap:8px; margin:4px 0; font-size:12px; }
  .bar { height:10px; background:#05080f; border-radius:99px; overflow:hidden; border:1px solid rgba(148,163,184,.2); }
  .fill { height:100%; background:#22d3ee; transition:width .06s; }
  .micfill { height:100%; background:linear-gradient(90deg,#10b981,#22d3ee); transition:width .06s; }
  button { background:#15253c; color:#e6eef9; border:1px solid rgba(56,189,248,.4); border-radius:8px; padding:7px 11px; font-weight:700; font-size:12px; cursor:pointer; margin:4px 4px 0 0; }
  button:hover { background:#1e3656; }
  button.active { border-color:#10b981; background:rgba(16,185,129,.26); color:#6ee7b7; }
  button.red { border-color:#ef4444; background:rgba(239,68,68,.2); color:#fecaca; }
  button.amber { border-color:#f59e0b; background:rgba(245,158,11,.2); color:#fde68a; }
  .badge { display:inline-block; padding:3px 10px; border-radius:99px; font-weight:800; font-size:12px; }
  img.cam { width:100%; border-radius:10px; border:1px solid rgba(34,211,238,.35); background:#03060c; display:block; }
  code { background:#05080f; padding:2px 6px; border-radius:5px; color:#67e8f9; font-size:11px; }
</style>
</head>
<body>
<h1>DroneRC · Virtual ESP32 + CAM + INMP441 Audio</h1>
<div class="sub">
  Phone Settings → <code>ESP32 Wi-Fi IP: 10.129.77.177</code> · <code>CAM URL: http://10.129.77.177:8088/stream</code> · UDP <code>4210</code> / Audio <code>4211</code>
</div>
<div class="grid">
  <div class="card">
    <div style="font-weight:800;color:#7c92ae;font-size:11px;margin-bottom:6px;letter-spacing:.7px">VIRTUAL ESP32-CAM LIVE VIDEO (/stream)</div>
    <img id="dashCam" class="cam" style="min-height:140px;" alt="Tap Show Preview or press CAM on phone">
    <div style="margin-top:6px;">
      <button id="c_prev" onclick="togglePrev()">Show Preview</button>
      <button id="c_web" onclick="act('cam_webcam')">Laptop Webcam</button>
      <button id="c_hor" onclick="act('cam_horizon')">Virtual Horizon</button>
      <span id="camstat" style="font-size:11px;color:#7c92ae;margin-left:6px;"></span>
    </div>
  </div>
  <div class="card">
    <div class="row"><span>State</span><span id="state" class="badge">LOCKED</span></div>
    <div class="row"><span>Phone Client</span><span id="client" class="val">Waiting…</span></div>
    <div class="row"><span>Packets RX</span><span id="pkts" class="val">0</span></div>
    <div class="row"><span>RX Age</span><span id="age" class="val">--</span></div>
    <div class="row"><span>iBUS Output (GPIO17)</span><span id="ibus" class="val">STOPPED</span></div>
    <div class="row"><span>Battery (GPIO34)</span><span id="bat" class="val">--</span></div>
    <div class="row"><span>GPS / Dist</span><span id="gps" class="val">--</span></div>
    <div style="margin-top:8px;font-weight:800;color:#7c92ae;font-size:11px;letter-spacing:.7px">INMP441 AUDIO (300–3400 Hz, DISARMED ONLY)</div>
    <div class="row"><span>Status</span><span id="mic" class="val">OFF</span></div>
    <div class="bar" style="margin-bottom:6px"><div id="micbar" class="micfill" style="width:0%"></div></div>
    <div>
      <button id="m_tone" onclick="act('mic_tone')">Test Tone</button>
      <button id="m_mic" onclick="act('mic_pc')">Real PC Mic</button>
      <button id="m_mute" onclick="act('mic_mute')">Mute</button>
    </div>
  </div>
  <div class="card">
    <div style="font-weight:800;color:#7c92ae;font-size:11px;margin-bottom:6px;letter-spacing:.7px">FAULT & SAFETY TESTS</div>
    <button class="amber" onclick="act('drop15')">Drop Signal 1.5s (Resume)</button>
    <button class="red" onclick="act('drop40')">Drop Signal 4.0s (Failsafe Lock)</button>
    <button class="amber" onclick="act('lowbat')">Toggle Low Battery (10.4 V)</button>
    <button onclick="act('reset')">Reset Battery & Home</button>
    <div style="margin-top:10px;font-size:12px;color:#7c92ae;line-height:1.45">
      • Tap <b>CAM</b> on the phone to see this live animated horizon react to your sticks.<br>
      • Tap <b>MIC</b> on the phone (while disarmed) to hear the voice-filtered audio live.<br>
      • Arming automatically blocks and mutes mic streaming.
    </div>
  </div>
</div>
<div class="card" style="margin-top:12px">
  <div style="font-weight:800;color:#7c92ae;font-size:11px;margin-bottom:6px;letter-spacing:.7px">LIVE 10-CHANNEL iBUS OUTPUT (1000–2000 µs)</div>
  <div id="chs"></div>
</div>
<script>
const labels = ['CH1 ROL','CH2 PIT','CH3 THR','CH4 YAW','CH5 ARM','CH6 MOD','CH7 BEEP','CH8 RTH','CH9 AUX','CH10 AUX'];
document.getElementById('chs').innerHTML = labels.map((l,i)=>`<div class="ch"><span>${l}</span><div class="bar"><div id="f${i}" class="fill"></div></div><span id="v${i}" class="val">1500</span></div>`).join('');
let prevOn = false;
function togglePrev(){
  prevOn = !prevOn;
  const img = document.getElementById('dashCam');
  if (prevOn) img.src = '/stream'; else img.removeAttribute('src');
  document.getElementById('c_prev').classList.toggle('active', prevOn);
  document.getElementById('c_prev').textContent = prevOn ? 'Hide Preview' : 'Show Preview';
}
async function act(a){ await fetch('/action?name='+a,{method:'POST'}); }
async function poll(){
  try {
    const d = await (await fetch('/state')).json();
    const st = d.dropActive ? 'SIGNAL DROPPED' : d.resumeWindow ? 'RESUMING (<3s)' : d.armed ? 'ARMED' : d.locked ? 'LOCKED' : 'READY';
    const sb = document.getElementById('state');
    sb.textContent = st;
    sb.style.background = d.armed ? 'rgba(16,185,129,.25)' : d.locked ? 'rgba(245,158,11,.22)' : d.dropActive ? 'rgba(239,68,68,.28)' : 'rgba(34,211,238,.2)';
    document.getElementById('client').textContent = d.client;
    document.getElementById('pkts').textContent = d.pktCount;
    document.getElementById('age').textContent = d.rxAgeMs < 90000 ? d.rxAgeMs+' ms' : '--';
    document.getElementById('ibus').textContent = d.ibusActive ? 'ACTIVE (~71 Hz)' : 'STOPPED';
    document.getElementById('bat').textContent = d.vbatV.toFixed(2)+' V ('+d.vbatPct+'%)';
    document.getElementById('gps').textContent = d.gpsSats+' sat · '+d.distM+' m ('+d.lat+', '+d.lon+')';
    document.getElementById('mic').textContent = d.micActive ? ('STREAMING: '+d.micMode.toUpperCase()) : (d.armed ? 'BLOCKED (ARMED)' : 'OFF');
    document.getElementById('micbar').style.width = (d.micActive ? d.micLevel : 0)+'%';
    document.getElementById('m_tone').classList.toggle('active', d.micMode==='tone');
    document.getElementById('m_mic').classList.toggle('active', d.micMode==='mic');
    document.getElementById('m_mute').classList.toggle('active', d.micMode==='mute');
    document.getElementById('c_web').classList.toggle('active', d.camMode==='webcam');
    document.getElementById('c_hor').classList.toggle('active', d.camMode==='horizon');
    document.getElementById('camstat').textContent = d.camMode==='webcam'
      ? (d.webcamOk ? 'Webcam LIVE ('+d.streamClients+')' : (d.streamClients>0 ? 'Opening webcam…' : 'Standby (auto ON with CAM)'))
      : 'Synthetic horizon';
    d.ch.forEach((v,i)=>{
      document.getElementById('v'+i).textContent = v;
      document.getElementById('f'+i).style.width = ((v-1000)/10)+'%';
      document.getElementById('f'+i).style.background = (i===4 && d.armed) ? '#10b981' : '#22d3ee';
    });
  } catch(e){}
}
setInterval(poll, 120);
poll();
</script>
</body>
</html>
"""


class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def do_GET(self):
        p = urlparse(self.path).path
        if p == "/":
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(DASH_HTML.encode("utf-8"))
        elif p == "/state":
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(json.dumps(SIM.snapshot()).encode("utf-8"))
        elif p == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=" + PART_BOUNDARY.decode())
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Cache-Control", "no-cache, private")
            self.end_headers()
            with SIM.lock:
                SIM.active_stream_clients += 1
            try:
                while True:
                    jpg = render_fpv_jpeg()
                    self.wfile.write(b"--" + PART_BOUNDARY + b"\r\n")
                    self.wfile.write(b"Content-Type: image/jpeg\r\n")
                    self.wfile.write(f"Content-Length: {len(jpg)}\r\n\r\n".encode())
                    self.wfile.write(jpg)
                    self.wfile.write(b"\r\n")
                    self.wfile.flush()
                    time.sleep(0.066)  # ~15 FPS
            except Exception:
                pass
            finally:
                with SIM.lock:
                    SIM.active_stream_clients = max(0, SIM.active_stream_clients - 1)
        else:
            self.send_response(404)
            self.end_headers()

    def do_POST(self):
        p = urlparse(self.path)
        if p.path == "/action":
            name = p.query.replace("name=", "")
            with SIM.lock:
                now = time.monotonic()
                if name == "drop15":
                    SIM.drop_until_t = now + 1.5
                elif name == "drop40":
                    SIM.drop_until_t = now + 4.0
                elif name == "lowbat":
                    SIM.low_bat_override = not SIM.low_bat_override
                    SIM.vbat_mv = 10400.0 if SIM.low_bat_override else 12450.0
                elif name == "mic_tone":
                    SIM.mic_mode = "tone"
                elif name == "mic_pc":
                    SIM.mic_mode = "mic" if HAS_SD else "tone"
                elif name == "mic_mute":
                    SIM.mic_mode = "mute"
                elif name == "cam_webcam":
                    SIM.cam_mode = "webcam" if HAS_CV2 else "horizon"
                elif name == "cam_horizon":
                    SIM.cam_mode = "horizon"
                elif name == "reset":
                    SIM.low_bat_override = False
                    SIM.vbat_mv = 12450.0
                    SIM.lat = SIM.home_lat
                    SIM.lon = SIM.home_lon
                    SIM.dist_m = 0
                    SIM.drop_until_t = 0.0
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b"ok")
        else:
            self.send_response(404)
            self.end_headers()


def main():
    threading.Thread(target=udp_server, daemon=True).start()
    threading.Thread(target=physics_loop, daemon=True).start()
    threading.Thread(target=audio_loop, daemon=True).start()
    threading.Thread(target=webcam_loop, daemon=True).start()
    server = http.server.ThreadingHTTPServer(("0.0.0.0", HTTP_PORT), Handler)
    print(f"[WEB] Dashboard : http://127.0.0.1:{HTTP_PORT}/")
    print(f"[CAM] FPV MJPEG : http://10.129.77.177:{HTTP_PORT}/stream (OpenCV={HAS_CV2})")
    print(f"[UDP] Ctrl/Telem: 0.0.0.0:{UDP_CTRL_PORT} | Audio: {UDP_AUDIO_PORT} (PC Mic={HAS_SD})")
    server.serve_forever()


if __name__ == "__main__":
    main()