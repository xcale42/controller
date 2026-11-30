/**
 * Team14 Mecanum BLE Controller — Main Application
 *
 * Manages Web Bluetooth (GATT) connectivity, non-blocking 30 Hz control packet
 * transmission with heartbeat keep-alive, multi-touch pointer-capture controls,
 * gyroscope tilt steering, Screen Wake Lock, and background safety failsafes.
 */
(() => {
  'use strict';

  const {
    SERVICE_UUID,
    CHAR_RX_UUID,
    CHAR_TX_UUID,
    LOOP_MS,
    HEARTBEAT_MS,
    GYRO_TAU_MS,
    clamp,
    shapeAxis,
    shapeJoystick,
    accelToDeg,
    shapeGyroDeg,
    encodeControlPacket,
    decodeBatteryTelemetry
  } = window.MecanumProtocol;

  // ==================== Application State ====================
  const state = { x: 0, y: 0, r: 0, fire: false, defend: false };

  let device = null;
  let rxChar = null;
  let txChar = null;
  let wakeLock = null;

  let isWriting = false;
  let pendingBytes = null;
  let lastPacketKey = '';
  let lastSentMs = 0;

  let joyMode = false;
  let gyroEnabled = false;

  // ==================== DOM References ====================
  const connectBtn  = document.getElementById('connectBtn');
  const statusBadge = document.getElementById('statusBadge');
  const statusText  = document.getElementById('statusText');
  const batBadge    = document.getElementById('batBadge');
  const modeBtn     = document.getElementById('modeBtn');
  const gyroBtn     = document.getElementById('gyroBtn');
  const rezeroBtn   = document.getElementById('rezeroBtn');
  const fsBtn       = document.getElementById('fsBtn');

  const leftSliderWrap = document.getElementById('leftSliderWrap');
  const strafeWrap     = document.getElementById('strafeWrap');
  const joyWrap        = document.getElementById('joyWrap');

  const trackY = document.getElementById('trackY');
  const thumbY = document.getElementById('thumbY');
  const trackX = document.getElementById('trackX');
  const thumbX = document.getElementById('thumbX');
  const trackR = document.getElementById('trackR');
  const thumbR = document.getElementById('thumbR');
  const joyPad = document.getElementById('joyPad');
  const joyThumb = document.getElementById('joyThumb');

  const fireBtn   = document.getElementById('fireBtn');
  const defendBtn = document.getElementById('defendBtn');

  // ==================== Fullscreen Toggle ====================
  function getFullscreenEl() {
    return document.fullscreenElement || document.webkitFullscreenElement || null;
  }

  function updateFsBtn() {
    const isFs = Boolean(getFullscreenEl());
    fsBtn.textContent = isFs ? 'EXIT' : 'FULL';
    fsBtn.classList.toggle('active', isFs);
  }

  fsBtn.addEventListener('click', async () => {
    try {
      if (!getFullscreenEl()) {
        const root = document.documentElement;
        if (root.requestFullscreen) await root.requestFullscreen();
        else if (root.webkitRequestFullscreen) root.webkitRequestFullscreen();
      } else {
        if (document.exitFullscreen) await document.exitFullscreen();
        else if (document.webkitExitFullscreen) document.webkitExitFullscreen();
      }
    } catch {
      // Fullscreen requests may be blocked in embedded frames or unsupported browsers.
    }
    updateFsBtn();
  });

  document.addEventListener('fullscreenchange', updateFsBtn);
  document.addEventListener('webkitfullscreenchange', updateFsBtn);

  // ==================== Geometry & Telemetry Helpers ====================
  /**
   * Compute maximum thumb travel distance while preserving uniform edge padding.
   */
  function getMaxTravel(el, thumb, lockX, lockY) {
    const rect = el.getBoundingClientRect();
    const thumbSize = thumb.offsetWidth || 46;
    if (lockX && !lockY) {
      return { maxRx: 1, maxRy: Math.max(1, (rect.height - rect.width) / 2) };
    }
    if (lockY && !lockX) {
      return { maxRx: Math.max(1, (rect.width - rect.height) / 2), maxRy: 1 };
    }
    const refGap = Math.max(6, (trackY.offsetWidth - thumbSize) / 2 || 8);
    const maxR = Math.max(1, rect.width / 2 - thumbSize / 2 - refGap);
    return { maxRx: maxR, maxRy: maxR };
  }

  function updateBatteryBadge(dataView) {
    const telemetry = decodeBatteryTelemetry(dataView);
    if (!telemetry) return;

    batBadge.textContent = `12V: ${telemetry.pct}% (${telemetry.volts}V)`;
    batBadge.className = `badge ${telemetry.level}${telemetry.isHolding ? ' holding' : ''}`;
  }

  // ==================== BLE Write Queue & 30 Hz Control Loop ====================
  async function enqueueWrite(bytes) {
    if (!rxChar) return;
    if (isWriting) {
      // Always coalesce queued writes to the latest control state to minimize latency.
      pendingBytes = bytes;
      return;
    }

    isWriting = true;
    try {
      if (rxChar.writeValueWithoutResponse) {
        await rxChar.writeValueWithoutResponse(bytes);
      } else {
        await rxChar.writeValue(bytes);
      }
    } catch {
      // Transient GATT busy errors are recovered on the next heartbeat tick.
    } finally {
      isWriting = false;
      if (pendingBytes) {
        const next = pendingBytes;
        pendingBytes = null;
        enqueueWrite(next);
      }
    }
  }

  setInterval(() => {
    if (!rxChar) return;
    const now = performance.now();
    const pkt = encodeControlPacket(state);
    const key = pkt.join(',');
    if (key !== lastPacketKey || now - lastSentMs >= HEARTBEAT_MS) {
      lastPacketKey = key;
      lastSentMs = now;
      enqueueWrite(pkt);
    }
  }, LOOP_MS);

  // ==================== Wake Lock & Safety Failsafes ====================
  async function acquireWakeLock() {
    if (!('wakeLock' in navigator)) return;
    try {
      wakeLock = await navigator.wakeLock.request('screen');
    } catch {
      // Wake lock can be rejected on low-battery or background tabs.
    }
  }

  function releaseWakeLock() {
    if (wakeLock) {
      wakeLock.release().catch(() => {});
      wakeLock = null;
    }
  }

  function syncFireBtn() {
    fireBtn.classList.toggle('pressed', state.fire);
    fireBtn.setAttribute('aria-pressed', String(state.fire));
    fireBtn.textContent = state.fire ? 'FIRE: ON' : 'FIRE';
  }

  function syncDefendBtn() {
    defendBtn.classList.toggle('pressed', state.defend);
    defendBtn.setAttribute('aria-pressed', String(state.defend));
  }

  function resetAllControls() {
    state.x = 0;
    state.y = 0;
    state.r = 0;
    state.fire = false;
    state.defend = false;

    [thumbX, thumbY, thumbR, joyThumb].forEach((thumb) => {
      thumb.style.transform = 'translate(-50%, -50%)';
    });
    trackX.setAttribute('aria-valuenow', '0');
    trackY.setAttribute('aria-valuenow', '0');
    trackR.setAttribute('aria-valuenow', '0');
    syncFireBtn();
    syncDefendBtn();

    if (rxChar) {
      const pkt = encodeControlPacket(state);
      lastPacketKey = pkt.join(',');
      lastSentMs = performance.now();
      enqueueWrite(pkt);
    }
  }

  document.addEventListener('visibilitychange', () => {
    if (document.hidden) {
      resetAllControls();
    } else if (rxChar) {
      acquireWakeLock();
    }
  });

  window.addEventListener('pagehide', resetAllControls);
  window.addEventListener('blur', resetAllControls);

  // ==================== BLE Connection Management ====================
  function setStatus(text, stateClass = 'disconnected') {
    statusText.textContent = text;
    statusBadge.className = `conn-status ${stateClass}`;
  }

  function onTxNotify(event) {
    updateBatteryBadge(event.target.value);
  }

  async function connectGatt(bleDevice) {
    setStatus('CONNECTING...', 'connecting');
    const server = await bleDevice.gatt.connect();
    const service = await server.getPrimaryService(SERVICE_UUID);
    rxChar = await service.getCharacteristic(CHAR_RX_UUID);
    txChar = await service.getCharacteristic(CHAR_TX_UUID);

    txChar.removeEventListener('characteristicvaluechanged', onTxNotify);
    txChar.addEventListener('characteristicvaluechanged', onTxNotify);
    await txChar.startNotifications();

    lastPacketKey = '';
    setStatus('CONNECTED', 'connected');
    connectBtn.textContent = 'DISCONNECT';
    connectBtn.classList.remove('primary');
    connectBtn.classList.add('danger');
    acquireWakeLock();
  }

  function onDisconnected() {
    rxChar = null;
    txChar = null;
    isWriting = false;
    pendingBytes = null;
    state.fire = false;
    state.defend = false;
    syncFireBtn();
    syncDefendBtn();
    batBadge.classList.remove('holding');
    releaseWakeLock();

    setStatus('DISCONNECTED', 'disconnected');
    connectBtn.textContent = 'CONNECT';
    connectBtn.classList.remove('danger');
    connectBtn.classList.add('primary');
  }

  connectBtn.addEventListener('click', async () => {
    if (!navigator.bluetooth) {
      setStatus('WEB BLUETOOTH UNSUPPORTED', 'disconnected');
      return;
    }

    if (device && device.gatt.connected) {
      resetAllControls();
      device.gatt.disconnect();
      return;
    }

    try {
      if (!device) {
        device = await navigator.bluetooth.requestDevice({
          filters: [{ services: [SERVICE_UUID] }]
        });
        device.addEventListener('gattserverdisconnected', onDisconnected);
      }
      await connectGatt(device);
    } catch (err) {
      // Allow choosing another device if previous cached handle failed to reconnect.
      if (err && err.name !== 'NotFoundError' && device && !device.gatt.connected) {
        device.removeEventListener('gattserverdisconnected', onDisconnected);
        device = null;
      }
      setStatus('DISCONNECTED', 'disconnected');
      console.error('BLE connection error:', err);
    }
  });

  // ==================== Unified Touch Pad (1D Sliders + 2D Joystick) ====================
  function setupPad(el, thumb, { lockX = false, lockY = false, onChange }) {
    let activeId = null;
    let rect = null;
    let maxRx = 1;
    let maxRy = 1;

    const update = (e) => {
      let dx = lockX ? 0 : e.clientX - (rect.left + rect.width / 2);
      let dy = lockY ? 0 : e.clientY - (rect.top + rect.height / 2);

      if (!lockX && !lockY) {
        const dist = Math.hypot(dx, dy);
        if (dist > maxRx) {
          dx *= maxRx / dist;
          dy *= maxRx / dist;
        }
      } else {
        dx = clamp(dx, -maxRx, maxRx);
        dy = clamp(dy, -maxRy, maxRy);
      }

      thumb.style.transform = `translate(calc(-50% + ${dx}px), calc(-50% + ${dy}px))`;
      onChange(lockX ? 0 : dx / maxRx, lockY ? 0 : -dy / maxRy);
    };

    el.addEventListener('pointerdown', (e) => {
      if (activeId !== null) return;
      activeId = e.pointerId;
      el.setPointerCapture(activeId);
      rect = el.getBoundingClientRect();
      const limits = getMaxTravel(el, thumb, lockX, lockY);
      maxRx = limits.maxRx;
      maxRy = limits.maxRy;
      update(e);
    });

    el.addEventListener('pointermove', (e) => {
      if (e.pointerId === activeId) update(e);
    });

    const end = (e) => {
      if (e.pointerId !== activeId) return;
      activeId = null;
      thumb.style.transform = 'translate(-50%, -50%)';
      onChange(0, 0);
    };

    el.addEventListener('pointerup', end);
    el.addEventListener('pointercancel', end);
    el.addEventListener('lostpointercapture', end);
  }

  setupPad(trackY, thumbY, {
    lockX: true,
    onChange: (_, ny) => {
      if (!gyroEnabled) {
        state.y = shapeAxis(ny);
        trackY.setAttribute('aria-valuenow', String(state.y));
      }
    }
  });

  setupPad(trackX, thumbX, {
    lockY: true,
    onChange: (nx) => {
      state.x = shapeAxis(nx);
      trackX.setAttribute('aria-valuenow', String(state.x));
    }
  });

  setupPad(trackR, thumbR, {
    lockY: true,
    onChange: (nx) => {
      if (!gyroEnabled) {
        state.r = shapeAxis(nx);
        trackR.setAttribute('aria-valuenow', String(state.r));
      }
    }
  });

  setupPad(joyPad, joyThumb, {
    onChange: (nx, ny) => {
      if (!gyroEnabled) {
        const out = shapeJoystick(nx, ny);
        state.x = out.x;
        state.y = out.y;
      }
    }
  });

  // ==================== Action Buttons (Fire: Toggle | Defend: Hold) ====================
  fireBtn.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    state.fire = !state.fire;
    syncFireBtn();
  });

  function setupHoldButton(btn, stateKey, onSync) {
    let activeId = null;

    btn.addEventListener('pointerdown', (e) => {
      e.preventDefault();
      if (activeId !== null) return;
      activeId = e.pointerId;
      btn.setPointerCapture(activeId);
      state[stateKey] = true;
      onSync();
    });

    const release = (e) => {
      if (e.pointerId !== activeId) return;
      activeId = null;
      state[stateKey] = false;
      onSync();
    };

    btn.addEventListener('pointerup', release);
    btn.addEventListener('pointercancel', release);
    btn.addEventListener('lostpointercapture', release);
  }

  setupHoldButton(defendBtn, 'defend', syncDefendBtn);

  // ==================== Control Mode Switch (Slider <-> 360° Joy) ====================
  modeBtn.addEventListener('click', () => {
    joyMode = !joyMode;
    modeBtn.textContent = joyMode ? 'MODE: 360° JOY' : 'MODE: SLIDER';
    leftSliderWrap.classList.toggle('hidden', joyMode);
    strafeWrap.classList.toggle('hidden', joyMode);
    joyWrap.classList.toggle('hidden', !joyMode);
    if (!gyroEnabled) {
      state.x = 0;
      state.y = 0;
    }
  });

  // ==================== Gyroscope Tilt Steering (Y: Throttle, X-Tilt: Rotate) ====================
  let baseTiltX = null;
  let baseTiltY = null;
  let smoothTiltX = 0;
  let smoothTiltY = 0;
  let lastMotionMs = 0;

  function syncGyroVisuals(r, y) {
    const limR = getMaxTravel(trackR, thumbR, false, true);
    const limY = getMaxTravel(trackY, thumbY, true, false);
    const offR = (r / 100) * limR.maxRx;
    const offY = (-y / 100) * limY.maxRy;
    thumbR.style.transform = `translate(calc(-50% + ${offR}px), -50%)`;
    thumbY.style.transform = `translate(-50%, calc(-50% + ${offY}px))`;
    trackR.setAttribute('aria-valuenow', String(r));
    trackY.setAttribute('aria-valuenow', String(y));
  }

  function handleMotion(event) {
    if (!gyroEnabled) return;
    const ag = event.accelerationIncludingGravity;
    if (!ag || ag.x === null || ag.y === null || ag.z === null) return;

    const angle = (screen.orientation && screen.orientation.angle !== undefined)
      ? screen.orientation.angle
      : (window.orientation || 0);

    let rawAx = ag.x;
    const rawAy = ag.z;
    if (angle === 90) {
      rawAx = -ag.y;
    } else if (angle === 270 || angle === -90) {
      rawAx = ag.y;
    }

    const degX = accelToDeg(rawAx);
    const degY = accelToDeg(rawAy);
    const now = performance.now();

    if (baseTiltX === null || baseTiltY === null) {
      baseTiltX = smoothTiltX = degX;
      baseTiltY = smoothTiltY = degY;
      lastMotionMs = now;
      return;
    }

    const dt = clamp(now - lastMotionMs, 1, 200);
    lastMotionMs = now;
    const alpha = 1 - Math.exp(-dt / GYRO_TAU_MS);

    smoothTiltX += alpha * (degX - smoothTiltX);
    smoothTiltY += alpha * (degY - smoothTiltY);

    state.r = -shapeGyroDeg(smoothTiltX - baseTiltX);
    state.y = shapeGyroDeg(smoothTiltY - baseTiltY);
    syncGyroVisuals(state.r, state.y);
  }

  function setGyroTouchDisabled(disabled) {
    trackY.classList.toggle('disabled', disabled);
    trackR.classList.toggle('disabled', disabled);
    joyPad.classList.toggle('disabled', disabled);
  }

  rezeroBtn.addEventListener('click', () => {
    baseTiltX = null;
    baseTiltY = null;
  });

  gyroBtn.addEventListener('click', async () => {
    if (gyroEnabled) {
      gyroEnabled = false;
      baseTiltX = null;
      baseTiltY = null;
      window.removeEventListener('devicemotion', handleMotion);
      gyroBtn.textContent = 'GYRO: OFF';
      gyroBtn.classList.remove('active');
      rezeroBtn.classList.add('hidden');
      setGyroTouchDisabled(false);
      state.r = 0;
      state.y = 0;
      syncGyroVisuals(0, 0);
      return;
    }

    if (typeof DeviceMotionEvent !== 'undefined' && typeof DeviceMotionEvent.requestPermission === 'function') {
      try {
        const res = await DeviceMotionEvent.requestPermission();
        if (res !== 'granted') {
          alert('Motion sensor permission denied.');
          return;
        }
      } catch (err) {
        alert(`Gyroscope permission error: ${err.message}`);
        return;
      }
    }

    // Gyroscope mode uses the slider layout so live tilt feedback maps to Y and R tracks.
    if (joyMode) {
      joyMode = false;
      modeBtn.textContent = 'MODE: SLIDER';
      leftSliderWrap.classList.remove('hidden');
      strafeWrap.classList.remove('hidden');
      joyWrap.classList.add('hidden');
      state.x = 0;
    }

    baseTiltX = null;
    baseTiltY = null;
    gyroEnabled = true;
    window.addEventListener('devicemotion', handleMotion);
    gyroBtn.textContent = 'GYRO: ON';
    gyroBtn.classList.add('active');
    rezeroBtn.classList.remove('hidden');
    setGyroTouchDisabled(true);
  });

  // Check Web Bluetooth availability on startup.
  if (!navigator.bluetooth) {
    setStatus('BLE UNAVAILABLE', 'disconnected');
  }
})();
