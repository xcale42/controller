/**
 * Team14 Mecanum BLE Protocol & Input Shaping Utilities
 *
 * Implements the Nordic UART Service (NUS) binary protocol used by the
 * Team14 ESP32 Mecanum firmware, along with deadzone and exponential curve
 * shaping for 1D sliders, 2D radial joysticks, and accelerometer tilt input.
 */
(() => {
  'use strict';

  // ==================== BLE GATT Constants (Nordic UART Service) ====================
  const SERVICE_UUID = '6e400001-b5a3-f393-e0a9-e50e24dcca9e';
  const CHAR_RX_UUID = '6e400002-b5a3-f393-e0a9-e50e24dcca9e'; // Write: Host -> ESP32
  const CHAR_TX_UUID = '6e400003-b5a3-f393-e0a9-e50e24dcca9e'; // Notify: ESP32 -> Host

  // ==================== Binary Packet Headers ====================
  const PKT_BATTERY = 0xBB; // [0xBB, pct (uint8), voltsX10 (uint8), isHolding (uint8), iotFlags (uint8)]
  const PKT_CONTROL = 0xCC; // [0xCC, x (int8), y (int8), r (int8), flags (bits0-1: actions, bits2-7: maxPwm)]

  // ==================== Dynamic PWM Ceiling Constants ====================
  const PWM_LIMIT_MIN     = 80;
  const PWM_LIMIT_MAX     = 200;
  const PWM_LIMIT_DEFAULT = 150;
  const PWM_LIMIT_STEP    = 10;
  const PWM_PRESETS       = Object.freeze([100, 150, 180, 200]);

  // ==================== Control Timing Constants ====================
  const LOOP_MS      = 33;  // ~30 Hz control loop tick
  const HEARTBEAT_MS = 100; // Keep-alive resend interval (ESP32 failsafe is 500 ms)
  const GYRO_TAU_MS  = 160; // Exponential low-pass filter time constant for tilt

  const clamp = (value, min, max) => Math.max(min, Math.min(max, value));

  /**
   * Wrap an angle delta into (-180, 180] degrees to avoid discontinuity across +/-180.
   * @param {number} deg
   * @returns {number}
   */
  function wrapAngleDeg(deg) {
    const wrapped = (((deg + 180) % 360) + 360) % 360 - 180;
    return wrapped === -180 ? 180 : wrapped;
  }

  /**
   * Apply a 1D deadzone and blended quadratic/linear response curve for sliders.
   * @param {number} value - Normalized input in [-1, 1].
   * @param {number} [deadzone=0.08] - Deadzone threshold in [0, 1).
   * @returns {number} Integer command in [-100, 100].
   */
  function shapeAxis(value, deadzone = 0.08) {
    const abs = Math.abs(value);
    if (abs < deadzone) return 0;
    const norm = clamp((abs - deadzone) / (1 - deadzone), 0, 1);
    return Math.round(Math.sign(value) * (0.7 * norm * norm + 0.3 * norm) * 100);
  }

  /**
   * Apply a 2D radial deadzone and response curve to preserve true 360-degree angles.
   * @param {number} nx - Normalized horizontal input in [-1, 1].
   * @param {number} ny - Normalized vertical input in [-1, 1].
   * @param {number} [deadzone=0.08] - Radial deadzone threshold in [0, 1).
   * @returns {{ x: number, y: number }} Integer commands in [-100, 100].
   */
  function shapeJoystick(nx, ny, deadzone = 0.08) {
    const mag = Math.hypot(nx, ny);
    if (mag < deadzone) return { x: 0, y: 0 };
    const norm = clamp((mag - deadzone) / (1 - deadzone), 0, 1);
    const curved = 0.7 * norm * norm + 0.3 * norm;
    return {
      x: Math.round((nx / mag) * curved * 100),
      y: Math.round((ny / mag) * curved * 100)
    };
  }

  /**
   * Convert gravity acceleration component (m/s^2) to tilt angle in degrees.
   * @param {number} accel - Gravity acceleration component in m/s^2.
   * @returns {number} Tilt angle in [-90, 90] degrees.
   */
  function accelToDeg(accel) {
    return Math.asin(clamp(accel / 9.81, -1, 1)) * (180 / Math.PI);
  }

  /**
   * Compute orientation-compensated roll (steering) and pitch (throttle) angles
   * in degrees using atan2 to prevent flat-phone folding and reduce roll-pitch coupling.
   * @param {{ x: number, y: number, z: number }} ag - accelerationIncludingGravity
   * @param {number} [screenAngle=0] - Screen orientation angle (0, 90, 180, 270/-90).
   * @param {boolean} [invertAxes=false] - Invert accelerometer sign (e.g., iOS/WebKit).
   * @returns {{ degX: number, degY: number }}
   */
  function computeTiltAngles(ag, screenAngle = 0, invertAxes = false) {
    const sign = invertAxes ? -1 : 1;
    const ax = ag.x * sign;
    const ay = ag.y * sign;
    const az = ag.z * sign;

    let sx = ax;
    let sy = ay;
    if (screenAngle === 90) {
      sx = -ay;
      sy = ax;
    } else if (screenAngle === 270 || screenAngle === -90) {
      sx = ay;
      sy = -ax;
    } else if (screenAngle === 180) {
      sx = -ax;
      sy = -ay;
    }

    const degX = Math.atan2(sx, Math.hypot(sy, az)) * (180 / Math.PI);
    const degY = Math.atan2(az, sy) * (180 / Math.PI);
    return { degX, degY };
  }

  /**
   * Shape tilt delta degrees with deadzone and smooth acceleration curve.
   * @param {number} deltaDeg - Relative tilt angle from zero reference.
   * @param {number} [deadzoneDeg=8] - Tilt deadzone in degrees.
   * @param {number} [maxDeg=32] - Tilt angle for full 100% output.
   * @returns {number} Integer command in [-100, 100].
   */
  function shapeGyroDeg(deltaDeg, deadzoneDeg = 8, maxDeg = 32) {
    const abs = Math.abs(deltaDeg);
    if (abs <= deadzoneDeg) return 0;
    const norm = clamp((abs - deadzoneDeg) / (maxDeg - deadzoneDeg), 0, 1);
    return Math.round(Math.sign(deltaDeg) * (0.75 * norm * norm + 0.25 * norm) * 100);
  }

  /**
   * Encode controller state into a 5-byte binary packet: [0xCC, x, y, r, flags].
   * Bits 0-1 carry FIRE/DEFEND; bits 2-7 carry encoded maxPwm = 78 + code * 2
   * (range 80-200, backwards-compatible with legacy 5-byte receivers).
   * @param {{ x: number, y: number, r: number, fire: boolean, defend: boolean, maxPwm?: number }} state
   * @returns {Uint8Array}
   */
  function encodeControlPacket(state) {
    const buf = new Uint8Array(5);
    const view = new DataView(buf.buffer);
    buf[0] = PKT_CONTROL;
    view.setInt8(1, clamp(Math.round(state.x), -100, 100));
    view.setInt8(2, clamp(Math.round(state.y), -100, 100));
    view.setInt8(3, clamp(Math.round(state.r), -100, 100));
    const maxPwm = clamp(
      Math.round(state.maxPwm === undefined ? PWM_LIMIT_DEFAULT : state.maxPwm),
      PWM_LIMIT_MIN,
      PWM_LIMIT_MAX
    );
    const pwmCode = clamp(Math.round((maxPwm - 78) / 2), 1, 63);
    buf[4] = (state.fire ? 1 : 0) | (state.defend ? 2 : 0) | (pwmCode << 2);
    return buf;
  }

  /**
   * Decode a 3S 18650 battery & live robot state telemetry packet:
   * [0xBB, pct, voltsX10, isHolding?, stateFlags?].
   * stateFlags: bit 0 = Wi-Fi, bit 1 = MQTT, bit 2 = DEFEND active, bit 3 = FIRE active.
   * @param {DataView} dataView - Raw GATT notification DataView.
   * @returns {{
   *   pct: number,
   *   volts: string,
   *   isHolding: boolean,
   *   level: 'ok'|'warn'|'low',
   *   wifiConnected: boolean | null,
   *   mqttConnected: boolean | null,
   *   defendActive: boolean | null,
   *   fireActive: boolean | null
   * } | null}
   */
  function decodeBatteryTelemetry(dataView) {
    if (!dataView || dataView.byteLength < 3 || dataView.getUint8(0) !== PKT_BATTERY) {
      return null;
    }
    const pct = clamp(dataView.getUint8(1), 0, 100);
    const volts = (dataView.getUint8(2) / 10).toFixed(1);
    const isHolding = dataView.byteLength >= 4 && dataView.getUint8(3) === 1;
    const stateFlags = dataView.byteLength >= 5 ? dataView.getUint8(4) : null;
    const wifiConnected = stateFlags !== null ? (stateFlags & 0x01) !== 0 : null;
    const mqttConnected = stateFlags !== null ? (stateFlags & 0x02) !== 0 : null;
    const defendActive = stateFlags !== null ? (stateFlags & 0x04) !== 0 : null;
    const fireActive = stateFlags !== null ? (stateFlags & 0x08) !== 0 : null;
    const level = pct <= 20 ? 'low' : pct <= 45 ? 'warn' : 'ok';
    return { pct, volts, isHolding, level, wifiConnected, mqttConnected, defendActive, fireActive };
  }

  window.MecanumProtocol = Object.freeze({
    SERVICE_UUID,
    CHAR_RX_UUID,
    CHAR_TX_UUID,
    PKT_BATTERY,
    PKT_CONTROL,
    PWM_LIMIT_MIN,
    PWM_LIMIT_MAX,
    PWM_LIMIT_DEFAULT,
    PWM_LIMIT_STEP,
    PWM_PRESETS,
    LOOP_MS,
    HEARTBEAT_MS,
    GYRO_TAU_MS,
    clamp,
    wrapAngleDeg,
    shapeAxis,
    shapeJoystick,
    accelToDeg,
    computeTiltAngles,
    shapeGyroDeg,
    encodeControlPacket,
    decodeBatteryTelemetry
  });
})();
