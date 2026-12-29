# Drone RC — 10-Channel Wi-Fi RC Transmitter (Android + ESP32 + iBUS)

![Drone RC Hero](linkedin_images/1_hero_app_showcase.jpg)

A full-stack **10-channel Wi-Fi RC transmitter** Android app with **ESP32 iBUS receiver firmware**, **ESP32-CAM live FPV video + native H.264 `.mp4` recording**, **disarmed-only INMP441 voice-filtered microphone streaming**, and a **Python virtual hardware simulator** for testing without a drone.

---

## Features

![Features Summary](linkedin_images/3_features_summary_card.jpg)

### Android App (`com.dronerc`)
- **Landscape Dark Cockpit UI** (`KEEP_SCREEN_ON`, immersive full screen) bundled offline inside the APK.
- **10-Channel Control (AETR):**
  - Left stick: **Throttle** (stays put) & **Yaw** (springs to center)
  - Right stick: **Pitch** & **Roll** (spring to center)
  - Animated SVG halo rings responding to stick deflection and link/arm state
  - `CH5` Arm (**hold 0.8 s to arm**, 1-tap disarm)
  - `CH6` 3-Position Flight Mode (`STAB / ALT / LOIT`)
  - `CH7` Beeper, `CH8` Return-to-Home (RTH), `CH9–CH10` aux sliders
- **Safety & Telemetry:**
  - Status badges: `NO LINK` / `LOCKED` / `READY` / `ARMED` / `RESUMING`
  - Flight timer, RTT link delay (ms), battery voltage & % with **low-battery vibration alert (≤ 20%)**
  - GPS satellite count, distance from takeoff, and persisted **last drone location** (tap to copy)
  - Persistent settings: **trims, expo curve, 50/75/100% rate, CH1–CH10 reverse**
- **Camera & Recording:**
  - Live **ESP32-CAM MJPEG** viewer (floating PiP or full-screen cockpit background)
  - **`● REC`** button using native Android `MediaCodec` + `MediaMuxer` → saves **H.264 `.mp4`** directly to `Movies/DroneRC/`
- **Audio:**
  - Disarmed-only **INMP441 I2S microphone** playback over UDP port `4211` (hard-blocked while armed)
- **Built-in Developer Tools (`SET → ESP32 CODE`):**
  - Bundled `MAIN ESP32`, `ESP32-CAM`, `WIRING & PINS`, color-coded SVG `CIRCUIT DIAGRAM`, and `CUSTOM CODE` 28-byte UDP protocol spec with one-tap Copy/Save
  - Quick presets: **`SET FOR VIRTUAL`**, **`SET FOR ESP32`**, **`OPEN WI-FI`**, and Virtual Simulator dashboard link

---

## System Architecture

![Architecture](linkedin_images/2_hardware_architecture.jpg)

| Function | ESP32 Pin | Notes |
| --- | --- | --- |
| **iBUS TX → Flight Controller** | `GPIO17` | `Serial2` TX, `115200 8N1` |
| **Battery Voltage Divider** | `GPIO34` | `R1=100kΩ`, `R2=22kΩ` (**safe up to 4S LiPo / 16.8 V**). For **6S**, use `R2=12kΩ` and `VBAT_DIVIDER_RATIO 9.333f` |
| **GPS TX → ESP32 RX** | `GPIO16` | Optional NMEA GPS (`Serial1`, 9600 baud) |
| **ESP32 TX → GPS RX** | `GPIO4` | Optional |
| **INMP441 WS (L/R CLK)** | `GPIO25` | Tie **L/R → GND** (left channel) |
| **INMP441 SCK (BCLK)** | `GPIO26` | 16 kHz I2S clock |
| **INMP441 SD (DATA)** | `GPIO33` | **3.3V only** · 300–3400 Hz voice bandpass · disarmed only |
| **Status LED** | `GPIO2` | Solid = Armed, Fast blink = Locked, Slow blink = Ready |

**ESP32-CAM (separate AI-Thinker board):** joins `DroneRC-AP` with static IP `192.168.4.2` and serves MJPEG video on `http://192.168.4.2:81/stream`.

---

## Safety Rules (Enforced on Both Phone & ESP32)
1. Boots **`LOCKED`** until throttle ≤ `1020 µs` and arm switch (`CH5`) is OFF.
2. **Hold 0.8 s to arm** (refused if no link or throttle raised); **1 tap to disarm**.
3. ESP32 **stops iBUS output on `GPIO17`** if no valid UDP packet arrives for **0.3 s (300 ms)**.
4. Resumes an armed flight **only if signal returns within 3 s**; otherwise latches `DISARMED + LOCKED`.
5. **INMP441 mic streaming** is hard-disabled whenever armed, locked, or in failsafe.

---

## Custom Code Protocol (28-Byte Binary UDP)

Any Wi-Fi receiver can work with this app if it speaks this **little-endian** protocol on UDP port **`4210`** (~50 Hz):

### Control Packet (`Phone → ESP32`, 28 bytes)
| Bytes | Field | Description |
| --- | --- | --- |
| `0..1` | Header | `0xAA`, `0x55` |
| `2` | Flags | `bit0`=ARM, `bit1`=MIC request, `bit2`=Reset Home |
| `3` | `seq` | `0..255` counter |
| `4..5` | `txTimeMs` | `uint16` timestamp (echo back for RTT) |
| `6..25` | `CH1..CH10` | `uint16 × 10` (`1000–2000 µs`: AETR, Arm, Mode, Beeper, RTH, Aux1, Aux2) |
| `26..27` | Checksum | `uint16 = 0xFFFF - sum(bytes[0..25])` |

### Telemetry Reply (`ESP32 → Phone`, 28 bytes — **required**)
| Bytes | Field | Description |
| --- | --- | --- |
| `0..1` | Header | `0x55`, `0xAA` |
| `2` | `seq` | Echoed sequence number |
| `3` | Flags | `bit0`=ARMED, `bit1`=iBUS OK, `bit2`=LOCKED, `bit3`=GPS Fix, `bit4`=Home Set, `bit5`=Mic Active, `bit6`=3s Resume |
| `4..5` | `txTimeMs` | Echoed timestamp |
| `6..7` | `vbatMv` | `uint16` millivolts (`0` if unused) |
| `8` | `vbatPct` | `uint8` `0..100%` |
| `9` | `gpsSats` | `uint8` satellites |
| `10..13` | `latE7` | `int32` latitude × `1e7` |
| `14..17` | `lonE7` | `int32` longitude × `1e7` |
| `18..21` | `distM` | `uint32` distance from takeoff (m) |
| `22..23` | `rxAgeMs` | `uint16` ms since last packet |
| `24..25` | Reserved | `0, 0` |
| `26..27` | Checksum | `uint16 = 0xFFFF - sum(bytes[0..25])` |

> **Note:** Standard 2.4 GHz radio receivers (FlySky AFHDS-2A, ELRS, FrSky) cannot connect directly to a phone. Instead, connect **ESP32 `GPIO17`** to your flight controller's **iBUS RX pad** (or add an external RF bridge module like **A7105**).

---

## Project Structure

```text
android_app/
├── app/src/main/
│   ├── AndroidManifest.xml
│   ├── java/com/dronerc/MainActivity.java   # UDP link, AudioTrack, MediaCodec MP4 recorder, bridge
│   └── assets/
│       ├── index.html                       # Offline dark cockpit UI + settings + code/diagram viewer
│       └── firmware/                        # Bundled copies of ESP32 sketches & README
├── esp32_firmware/
│   ├── DroneRC_ESP32.ino                    # Main ESP32 SoftAP -> iBUS, VBAT, GPS, INMP441 mic
│   ├── ESP32CAM_Stream.ino                  # AI-Thinker ESP32-CAM MJPEG streamer
│   └── README.md
├── virtual_esp32_sim.py                     # Python simulator (UDP, fault injection, webcam, mic)
├── start_simulator.bat                      # Launch simulator with console & local IPv4
├── start_simulator_bg.vbs                   # Silent background launcher
├── stop_simulator.bat                       # Stop background simulator
├── linkedin_images/                         # Showcase graphics & app icon
└── DroneRC-debug.apk                        # Standalone debug APK (ready to sideload)
```

---

## Quick Start

### 1. Test Without Hardware (Virtual Simulator)
```bash
pip install opencv-python pillow numpy sounddevice
python virtual_esp32_sim.py
```
- Open **`http://127.0.0.1:8088/`** in your browser (or `http://<PC-IPv4>:8088/` from any mobile on the same Wi-Fi/hotspot/USB tether).
- In the Android app: **`SET` → `SET FOR VIRTUAL`** (update the IP if your PC's IPv4 differs).
- Toggle **Laptop Webcam**, **Virtual Horizon**, **Test Tone**, **Real PC Mic**, **Drop Signal 1.5 s / 4.0 s**, and **Low Battery (10.4 V)**.

### 2. Flash Real ESP32 Hardware
1. Open `esp32_firmware/DroneRC_ESP32.ino` in Arduino IDE (`Board: ESP32 Dev Module`).
2. *(Change the default Wi-Fi password before public/outdoor flights!)*
3. Set `ENABLE_GPS` / `ENABLE_INMP441` to `0` if those modules are not wired yet.
4. Upload, then optionally flash `esp32_firmware/ESP32CAM_Stream.ino` to an AI-Thinker ESP32-CAM.
5. Connect your phone's Wi-Fi to **`DroneRC-AP`**, tap **`SET FOR ESP32`**, remove propellers, and bench-test arm/disarm and 0.3 s failsafe first.

### 3. Build Android APK
```bash
gradle assembleDebug
```
*(Or sideload the prebuilt `DroneRC-debug.apk` directly onto Android 7.0+.)*
