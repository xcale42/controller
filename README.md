# Team14 Mecanum BLE Controller

A lightweight, zero-dependency **Web Bluetooth (BLE)** controller built for an ESP32-based Mecanum-wheel robot. Designed for low-latency landscape mobile operation and desktop browsers with full multi-touch pointer capture, gyroscope tilt steering, dynamic PWM limit control, and dedicated emergency stop (`E-STOP`).

**Live App:** https://xcale42.github.io/controller/

---

## Features

- **Web Bluetooth (Nordic UART Service)** — Direct browser-to-ESP32 BLE connection with a coalesced non-blocking write queue running at ~30 Hz (`33 ms`), immediate flush on discrete actions/stops, and `100 ms` heartbeat keep-alive packets (`500 ms` ESP32 failsafe).
- **Dual Drive Layouts + Desktop Keyboard**
  - **Slider Mode:** Independent vertical Throttle (`Y`), horizontal Strafe (`X`), and Rotation (`R`) tracks with deadzone and blended quadratic/linear response curves.
  - **360° Joystick Mode:** Radial omnidirectional joystick (`X` / `Y`) paired with an independent Rotation (`R`) slider.
  - **Dynamic PWM Ceiling (`80`–`200`):** Top-bar `− / PWM / +` stepper and one-tap gear presets (`100 / 150 / 180 / 200`), synced live over BLE (tuned for `minPwm ≈ 50` on 1.5 kHz ESP32 LEDC).
  - **Desktop Keyboard:** `W`/`S`/`A`/`D` (or Arrow keys) for Throttle & Strafe, `Q`/`E` for Rotate, `F` to toggle `FIRE`, `Shift` to hold `DEFEND`, `Space` / `Esc` for `E-STOP`, `1`–`4` for PWM presets, and `-`/`=` (or `[`/`]`) for `±10` PWM adjustment.
- **Gyroscope Tilt Steering** — Decoupled `atan2` accelerometer tilt control (`Y` throttle and `R` rotation) with low-pass filtering, iOS/Android axis normalization, one-tap **ZERO** recalibration, and automatic screen orientation handling.
- **Action Controls & Dedicated E-STOP** — `FIRE` (toggle), `DEFEND` (momentary hold), and **`E-STOP`** (bypasses ramp, locks 500 ms hard brake, and immediately cuts `FIRE` & `DEFEND`, distinct from normal joystick-release coast stop).
- **Live 4-Wheel Calibration & Flash Persistence (`TUNE`)** — Adjust per-wheel `gain` (`50%`–`130%`) and `minPwm` (`0`–`120`) live over BLE, apply 1-tap orthogonal straight/strafe drift trim, run timed straight/strafe/rotate test bursts with automatic stop, and persist settings to ESP32 NVS Flash (`Preferences`).
- **Multi-Channel Status Sync** — Live Wi-Fi / MQTT / E-STOP status pill and two-way sync for `FIRE` / `DEFEND` states triggered over MQTT, HTTP Web, or generic BLE text.
- **Built-in Safety Failsafes** — Automatically disables gyro, zeroes all axes, clears held keys/pointers, and releases action flags on tab switch (`visibilitychange`), window blur, page hide, lost pointer capture, or BLE disconnect; acquires Screen Wake Lock while connected.

---

## BLE GATT & Binary Protocol

### Service & Characteristics

| Role | UUID | Direction |
| :--- | :--- | :--- |
| Service (NUS) | `6e400001-b5a3-f393-e0a9-e50e24dcca9e` | Primary Service |
| RX Characteristic | `6e400002-b5a3-f393-e0a9-e50e24dcca9e` | Host -> ESP32 (`writeWithoutResponse`) |
| TX Characteristic | `6e400003-b5a3-f393-e0a9-e50e24dcca9e` | ESP32 -> Host (`notify`) |

### Control Packet (`Host -> ESP32`, 5 bytes)

| Byte | Type | Description |
| :--- | :--- | :--- |
| `0` | `uint8` | Header `0xCC` (`PKT_CONTROL`) |
| `1` | `int8` | Strafe `X` (`-100` to `100`) |
| `2` | `int8` | Throttle `Y` (`-100` to `100`) |
| `3` | `int8` | Rotate `R` (`-100` to `100`) |
| `4` | `uint8` | Bitmask: `bit 0 = FIRE`, `bit 1 = DEFEND`, `bits 2..7 = maxPwm` (`0` = default `150`; `1..63` = `78 + code × 2`, clamped `80`–`200`) |

### Emergency Stop Frame (`Host -> ESP32`, 5 bytes ASCII)

Sending ASCII `ESTOP` (`0x45 0x53 0x54 0x4F 0x50`) triggers an immediate hard-brake E-STOP (bypasses ramp, 500 ms dynamic brake, turns off `FIRE` & `DEFEND`).

### Status Telemetry Packet (`ESP32 -> Host`, 2 bytes)

| Byte | Type | Description |
| :--- | :--- | :--- |
| `0` | `uint8` | Header `0xBB` (`PKT_STATUS`) |
| `1` | `uint8` | State bitmask: `bit 0 = Wi-Fi`, `bit 1 = MQTT`, `bit 2 = DEFEND active`, `bit 3 = FIRE active`, `bit 4 = E-STOP braking` |

### 4-Wheel Calibration Write Packet (`Host -> ESP32`, 10 bytes)

| Byte | Type | Description |
| :--- | :--- | :--- |
| `0` | `uint8` | Header `0xCD` (`PKT_CALIB_SET`) |
| `1` | `uint8` | Action: `0 = live preview`, `1 = apply & save to Flash`, `2 = reset defaults & save`, `3 = request sync` |
| `2..5` | `uint8[4]` | Per-wheel gain % (`50`–`130` -> `0.50`–`1.30`) in order `[FL, FR, RL, RR]` |
| `6..9` | `uint8[4]` | Per-wheel `minPwm` (`0`–`120`) in order `[FL, FR, RL, RR]` |

### 4-Wheel Calibration Sync Packet (`ESP32 -> Host`, 10 bytes)

| Byte | Type | Description |
| :--- | :--- | :--- |
| `0` | `uint8` | Header `0xBC` (`PKT_CALIB_INFO`) |
| `1` | `uint8` | Flags: `bit 0 = stored in Flash`, `bit 1 = just-saved ACK` |
| `2..5` | `uint8[4]` | Current per-wheel gain % `[FL, FR, RL, RR]` |
| `6..9` | `uint8[4]` | Current per-wheel `minPwm` `[FL, FR, RL, RR]` |

---

## Project Structure

```text
controller/
├── index.html          # Main entry point (GitHub Pages root)
├── css/
│   └── styles.css      # Dark high-contrast responsive layout and touch controls
├── js/
│   ├── ble-protocol.js # BLE UUIDs, binary packet codec, and input shaping curves
│   └── app.js          # Web Bluetooth lifecycle, touch pads, gyro, and failsafes
├── LICENSE             # MIT License
└── README.md
```

---

## Usage & Browser Compatibility

1. Open https://xcale42.github.io/controller/ (or serve locally over HTTPS / `localhost`).
2. Click **CONNECT** and pair with the ESP32 advertising the Nordic UART Service (`team14`).
3. Use **MODE** to switch between **Slider** and **360° Joy**, or enable **GYRO** for tilt steering.

> **Note:** Web Bluetooth requires a Chromium-based browser (Chrome, Edge, Opera, or Bluefy on iOS) over HTTPS or `localhost`.

## Related Projects

- [Mecanum Simulator & Firmware Studio](https://github.com/xcale42/test) — Browser-based ESP32 Arduino C++ firmware emulator and 2D Mecanum kinematics simulator using the same `0xCC` control protocol.

## License

MIT License — see [LICENSE](./LICENSE) for details.
