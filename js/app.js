/**
 * Team14 Mecanum BLE Controller — Main Application
 *
 * Manages Web Bluetooth (GATT) connectivity, non-blocking 30 Hz control packet
 * transmission with 100 ms heartbeat keep-alive, multi-touch pointer-capture
 * controls, desktop keyboard driving, decoupled atan2 gyroscope tilt steering,
 * Screen Wake Lock, and background safety failsafes.
 */
(() => {
  'use strict';

  const {
    SERVICE_UUID,
    CHAR_RX_UUID,
    CHAR_TX_UUID,
    PKT_STATUS,
    PKT_CALIB_INFO,
    WHEEL_KEYS,
    CALIB_ACTION,
    CALIB_GAIN_MIN,
    CALIB_GAIN_MAX,
    CALIB_GAIN_DEFAULT,
    CALIB_MINPWM_MIN,
    CALIB_MINPWM_MAX,
    CALIB_MINPWM_DEFAULT,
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
    computeTiltAngles,
    shapeGyroDeg,
    encodeControlPacket,
    encodeEstopCommand,
    decodeStatusTelemetry,
    encodeCalibPacket,
    decodeCalibTelemetry
  } = window.MecanumProtocol;

  // Apple WebKit (iOS / iPadOS / Bluefy) reports accelerationIncludingGravity
  // with opposite sign relative to Android Chrome / W3C convention.
  const isAppleMobile = /iPhone|iPad|iPod/i.test(navigator.userAgent) ||
    (navigator.platform === 'MacIntel' && navigator.maxTouchPoints > 1);

  // ==================== Application State ====================
  const state = { x: 0, y: 0, r: 0, fire: false, defend: false, maxPwm: PWM_LIMIT_DEFAULT };

  let device = null;
  let rxChar = null;
  let txChar = null;
  let wakeLock = null;
  let connectedName = '';
  let wifiConnected = null;
  let mqttConnected = null;
  let remoteDefendActive = false;
  let estopActive = false;
  let lastLocalFireMs = 0;

  let isConnecting = false;
  let isWriting = false;
  let pendingDriveBytes = null;
  const priorityQueue = [];
  let lastPacketKey = '';
  let lastSentMs = 0;

  let joyMode = false;
  let gyroEnabled = false;
  let calModalOpen = false;
  let calibSyncState = 'offline';
  let testSpeed = 75;
  let testDurMs = 1500;
  let activeTest = null;

  const calibState = {
    gain: {
      fl: CALIB_GAIN_DEFAULT,
      fr: CALIB_GAIN_DEFAULT,
      rl: CALIB_GAIN_DEFAULT,
      rr: CALIB_GAIN_DEFAULT
    },
    minPwm: {
      fl: CALIB_MINPWM_DEFAULT,
      fr: CALIB_MINPWM_DEFAULT,
      rl: CALIB_MINPWM_DEFAULT,
      rr: CALIB_MINPWM_DEFAULT
    }
  };

  const controlResets = [];
  const pressedKeys = new Set();

  // ==================== DOM References ====================
  const connectBtn   = document.getElementById('connectBtn');
  const statusBadge  = document.getElementById('statusBadge');
  const statusText   = document.getElementById('statusText');
  const pwmDownBtn   = document.getElementById('pwmDownBtn');
  const pwmPresetBtn = document.getElementById('pwmPresetBtn');
  const pwmUpBtn     = document.getElementById('pwmUpBtn');
  const modeBtn      = document.getElementById('modeBtn');
  const gyroBtn     = document.getElementById('gyroBtn');
  const rezeroBtn   = document.getElementById('rezeroBtn');
  const tuneBtn     = document.getElementById('tuneBtn');
  const fsBtn       = document.getElementById('fsBtn');

  const calModal       = document.getElementById('calModal');
  const calSyncBadge   = document.getElementById('calSyncBadge');
  const calCloseBtn    = document.getElementById('calCloseBtn');
  const calTestStatus  = document.getElementById('calTestStatus');
  const calTestStopBtn = document.getElementById('calTestStopBtn');
  const calEstopBtn    = document.getElementById('calEstopBtn');
  const calSyncBtn     = document.getElementById('calSyncBtn');
  const calResetBtn    = document.getElementById('calResetBtn');
  const calSaveBtn     = document.getElementById('calSaveBtn');
  const calSliders     = Array.from(document.querySelectorAll('.cal-slider'));
  const calStepBtns    = Array.from(document.querySelectorAll('.cal-step'));
  const quickTrimBtns  = Array.from(document.querySelectorAll('[data-trim]'));
  const testRunBtns    = Array.from(document.querySelectorAll('.test-run-btn'));
  const testSpdBtns    = Array.from(document.querySelectorAll('[data-test-spd]'));
  const testDurBtns    = Array.from(document.querySelectorAll('[data-test-dur]'));

  const leftSliderWrap = document.getElementById('leftSliderWrap');
  const strafeWrap     = document.getElementById('strafeWrap');
  const joyWrap        = document.getElementById('joyWrap');

  const trackY   = document.getElementById('trackY');
  const thumbY   = document.getElementById('thumbY');
  const trackX   = document.getElementById('trackX');
  const thumbX   = document.getElementById('thumbX');
  const trackR   = document.getElementById('trackR');
  const thumbR   = document.getElementById('thumbR');
  const joyPad   = document.getElementById('joyPad');
  const joyThumb = document.getElementById('joyThumb');

  const fireBtn   = document.getElementById('fireBtn');
  const defendBtn = document.getElementById('defendBtn');
  const estopBtn  = document.getElementById('estopBtn');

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
    const refGap = Math.max(6, Math.round(rect.width * 0.04));
    const maxR = Math.max(1, rect.width / 2 - thumbSize / 2 - refGap);
    return { maxRx: maxR, maxRy: maxR };
  }

  function updateStatusTelemetry(dataView) {
    const telemetry = decodeStatusTelemetry(dataView);
    if (!telemetry) return;

    wifiConnected = telemetry.wifiConnected;
    mqttConnected = telemetry.mqttConnected;
    remoteDefendActive = telemetry.defendActive;
    estopActive = telemetry.estopActive;
    syncDefendBtn();
    syncEstopBtn();

    // Sync FIRE toggle with remote MQTT / HTTP / BLE-text changes while ignoring
    // brief echo window right after a local button toggle or E-STOP.
    if (performance.now() - lastLocalFireMs > 300 && state.fire !== telemetry.fireActive) {
      state.fire = telemetry.fireActive;
      syncFireBtn();
    }
    if (rxChar) renderConnectedStatus();
  }

  // ==================== BLE Write Queue & 30 Hz Control Loop ====================
  async function pumpWriteQueue() {
    if (!rxChar || isWriting) return;

    let nextBytes = null;
    let isDrive = false;
    if (priorityQueue.length > 0) {
      nextBytes = priorityQueue.shift().bytes;
    } else if (pendingDriveBytes) {
      nextBytes = pendingDriveBytes;
      pendingDriveBytes = null;
      isDrive = true;
    } else {
      return;
    }

    isWriting = true;
    try {
      if (rxChar.writeValueWithoutResponse) {
        await rxChar.writeValueWithoutResponse(nextBytes);
      } else {
        await rxChar.writeValue(nextBytes);
      }
    } catch {
      if (isDrive) {
        // Invalidate cached key so the very next 33 ms loop tick retries immediately.
        lastPacketKey = '';
      }
    } finally {
      isWriting = false;
      if (priorityQueue.length > 0 || pendingDriveBytes) {
        pumpWriteQueue();
      }
    }
  }

  function enqueueDriveWrite(bytes) {
    if (!rxChar) return null;
    pendingDriveBytes = bytes;
    return pumpWriteQueue();
  }

  function enqueuePriorityWrite(bytes, coalesceKey = null) {
    if (!rxChar) return null;
    if (coalesceKey) {
      const idx = priorityQueue.findIndex((item) => item.coalesceKey === coalesceKey);
      if (idx >= 0) {
        priorityQueue[idx].bytes = bytes;
        return pumpWriteQueue();
      }
    }
    priorityQueue.push({ bytes, coalesceKey });
    return pumpWriteQueue();
  }

  function flushControlPacket(force = false) {
    if (!rxChar) return null;
    const now = performance.now();
    const pkt = encodeControlPacket(state);
    const key = pkt.join(',');
    if (force || key !== lastPacketKey || now - lastSentMs >= HEARTBEAT_MS) {
      lastPacketKey = key;
      lastSentMs = now;
      return enqueueDriveWrite(pkt);
    }
    return null;
  }

  setInterval(() => {
    flushControlPacket(false);
  }, LOOP_MS);

  // ==================== Wake Lock & Visual Sync ====================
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
    const active = state.defend || remoteDefendActive;
    defendBtn.classList.toggle('pressed', active);
    defendBtn.setAttribute('aria-pressed', String(active));
    defendBtn.textContent = (remoteDefendActive && !state.defend) ? 'EXT: ON' : 'DEFEND';
  }

  function syncEstopBtn() {
    estopBtn.classList.toggle('pressed', estopActive);
  }

  function syncDriveVisuals(x, y, r) {
    const limR = getMaxTravel(trackR, thumbR, false, true);
    const offR = (r / 100) * limR.maxRx;
    thumbR.style.transform = `translate(calc(-50% + ${offR}px), -50%)`;
    trackR.setAttribute('aria-valuenow', String(r));

    if (joyMode) {
      const limJ = getMaxTravel(joyPad, joyThumb, false, false);
      let dx = (x / 100) * limJ.maxRx;
      let dy = (-y / 100) * limJ.maxRy;
      const dist = Math.hypot(dx, dy);
      if (dist > limJ.maxRx) {
        dx *= limJ.maxRx / dist;
        dy *= limJ.maxRx / dist;
      }
      joyThumb.style.transform = `translate(calc(-50% + ${dx}px), calc(-50% + ${dy}px))`;
    } else {
      const limX = getMaxTravel(trackX, thumbX, false, true);
      const limY = getMaxTravel(trackY, thumbY, true, false);
      const offX = (x / 100) * limX.maxRx;
      const offY = (-y / 100) * limY.maxRy;
      thumbX.style.transform = `translate(calc(-50% + ${offX}px), -50%)`;
      thumbY.style.transform = `translate(-50%, calc(-50% + ${offY}px))`;
      trackX.setAttribute('aria-valuenow', String(x));
      trackY.setAttribute('aria-valuenow', String(y));
    }
  }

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

  function setGyroTouchDisabled(disabled) {
    trackY.classList.toggle('disabled', disabled);
    trackR.classList.toggle('disabled', disabled);
    joyPad.classList.toggle('disabled', disabled);
  }

  function disableGyro(flush = false) {
    if (!gyroEnabled) return;
    gyroEnabled = false;
    baseTiltX = null;
    baseTiltY = null;
    window.removeEventListener('devicemotion', handleMotion);
    gyroBtn.textContent = 'GYRO: OFF';
    gyroBtn.classList.remove('active');
    rezeroBtn.classList.add('hidden');
    modeBtn.disabled = false;
    setGyroTouchDisabled(false);
    state.r = 0;
    state.y = 0;
    syncGyroVisuals(0, 0);
    if (flush) flushControlPacket(true);
  }

  function handleMotion(event) {
    if (!gyroEnabled) return;
    const ag = event.accelerationIncludingGravity;
    if (!ag || ag.x === null || ag.y === null || ag.z === null) return;

    const angle = (screen.orientation && screen.orientation.angle !== undefined)
      ? screen.orientation.angle
      : (window.orientation || 0);

    const { degX, degY } = computeTiltAngles(ag, angle, isAppleMobile);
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

    smoothTiltX += alpha * wrapAngleDeg(degX - smoothTiltX);
    smoothTiltY = wrapAngleDeg(smoothTiltY + alpha * wrapAngleDeg(degY - smoothTiltY));

    state.r = -shapeGyroDeg(wrapAngleDeg(smoothTiltX - baseTiltX));
    state.y = shapeGyroDeg(wrapAngleDeg(smoothTiltY - baseTiltY));
    syncGyroVisuals(state.r, state.y);
  }

  // ==================== Safety Failsafes & E-STOP ====================
  function resetAllControls(sendStopFrame = true) {
    stopTestRun(false);
    pressedKeys.clear();
    disableGyro(false);
    controlResets.forEach((reset) => reset());

    state.x = 0;
    state.y = 0;
    state.r = 0;
    lastLocalFireMs = performance.now();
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

    return sendStopFrame ? flushControlPacket(true) : null;
  }

  function triggerEstop() {
    resetAllControls(false);
    estopActive = true;
    syncEstopBtn();
    if (rxChar) {
      priorityQueue.length = 0;
      pendingDriveBytes = null;
      lastPacketKey = encodeControlPacket(state).join(',');
      lastSentMs = performance.now();
      enqueuePriorityWrite(encodeEstopCommand());
      renderConnectedStatus();
    } else {
      setTimeout(() => {
        estopActive = false;
        syncEstopBtn();
      }, 300);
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

  function renderConnectedStatus() {
    const parts = ['CONNECTED'];
    if (connectedName) parts.push(connectedName);
    if (mqttConnected === true) {
      parts.push('MQTT');
    } else if (wifiConnected === true) {
      parts.push('WIFI');
    } else if (wifiConnected === false) {
      parts.push('NO MQTT');
    }
    if (estopActive) parts.push('E-STOP');
    setStatus(parts.join(' · '), 'connected');
  }

  function onTxNotify(event) {
    const dv = event.target.value;
    if (!dv || dv.byteLength < 2) return;
    const hdr = dv.getUint8(0);
    if (hdr === PKT_STATUS) {
      updateStatusTelemetry(dv);
    } else if (hdr === PKT_CALIB_INFO) {
      updateCalibTelemetry(dv);
    }
  }

  async function connectGatt(bleDevice) {
    setStatus('CONNECTING...', 'connecting');
    try {
      const server = await bleDevice.gatt.connect();
      const service = await server.getPrimaryService(SERVICE_UUID);
      const nextRx = await service.getCharacteristic(CHAR_RX_UUID);
      const nextTx = await service.getCharacteristic(CHAR_TX_UUID);

      nextTx.removeEventListener('characteristicvaluechanged', onTxNotify);
      nextTx.addEventListener('characteristicvaluechanged', onTxNotify);
      await nextTx.startNotifications();

      rxChar = nextRx;
      txChar = nextTx;
      connectedName = bleDevice.name || '';
      wifiConnected = null;
      mqttConnected = null;
      remoteDefendActive = false;
      estopActive = false;
      calibSyncState = 'syncing';
      syncEstopBtn();
      syncCalibUi();
      lastPacketKey = '';

      renderConnectedStatus();
      connectBtn.textContent = 'DISCONNECT';
      connectBtn.classList.remove('primary');
      connectBtn.classList.add('danger');
      acquireWakeLock();
      flushControlPacket(true);
      enqueuePriorityWrite(encodeCalibPacket(CALIB_ACTION.GET, calibState));
    } catch (err) {
      rxChar = null;
      txChar = null;
      if (bleDevice.gatt && bleDevice.gatt.connected) {
        bleDevice.gatt.disconnect();
      }
      throw err;
    }
  }

  function onDisconnected() {
    rxChar = null;
    txChar = null;
    connectedName = '';
    wifiConnected = null;
    mqttConnected = null;
    remoteDefendActive = false;
    estopActive = false;
    calibSyncState = 'offline';
    isWriting = false;
    pendingDriveBytes = null;
    priorityQueue.length = 0;
    lastPacketKey = '';

    resetAllControls(false);
    syncEstopBtn();
    syncCalibUi();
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
    if (isConnecting) return;

    if (device && device.gatt.connected) {
      const stopWrite = resetAllControls();
      if (stopWrite) {
        await Promise.race([
          stopWrite,
          new Promise((resolve) => setTimeout(resolve, 50))
        ]);
      }
      if (device && device.gatt.connected) {
        device.gatt.disconnect();
      }
      return;
    }

    isConnecting = true;
    connectBtn.disabled = true;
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
    } finally {
      isConnecting = false;
      connectBtn.disabled = false;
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
      onChange(lockX ? 0 : dx / maxRx, lockY ? 0 : -dy / maxRy, false);
    };

    const reset = () => {
      if (activeId !== null) {
        const id = activeId;
        activeId = null;
        if (el.hasPointerCapture && el.hasPointerCapture(id)) {
          try { el.releasePointerCapture(id); } catch {}
        }
      }
      thumb.style.transform = 'translate(-50%, -50%)';
    };

    el.addEventListener('pointerdown', (e) => {
      if (activeId !== null) return;
      activeId = e.pointerId;
      try { el.setPointerCapture(activeId); } catch {}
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
      onChange(0, 0, true);
    };

    el.addEventListener('pointerup', end);
    el.addEventListener('pointercancel', end);
    el.addEventListener('lostpointercapture', end);

    controlResets.push(reset);
    return reset;
  }

  setupPad(trackY, thumbY, {
    lockX: true,
    onChange: (_, ny, isEnd) => {
      if (!gyroEnabled) {
        state.y = shapeAxis(ny);
        trackY.setAttribute('aria-valuenow', String(state.y));
        if (isEnd) flushControlPacket(true);
      }
    }
  });

  setupPad(trackX, thumbX, {
    lockY: true,
    onChange: (nx, _, isEnd) => {
      state.x = shapeAxis(nx);
      trackX.setAttribute('aria-valuenow', String(state.x));
      if (isEnd) flushControlPacket(true);
    }
  });

  setupPad(trackR, thumbR, {
    lockY: true,
    onChange: (nx, _, isEnd) => {
      if (!gyroEnabled) {
        state.r = shapeAxis(nx);
        trackR.setAttribute('aria-valuenow', String(state.r));
        if (isEnd) flushControlPacket(true);
      }
    }
  });

  setupPad(joyPad, joyThumb, {
    onChange: (nx, ny, isEnd) => {
      if (!gyroEnabled) {
        const out = shapeJoystick(nx, ny);
        state.x = out.x;
        state.y = out.y;
        if (isEnd) flushControlPacket(true);
      }
    }
  });

  // ==================== Action Buttons (Fire: Toggle | Defend: Hold) ====================
  fireBtn.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    lastLocalFireMs = performance.now();
    state.fire = !state.fire;
    syncFireBtn();
    flushControlPacket(true);
  });

  function setupHoldButton(btn, stateKey, onSync) {
    let activeId = null;

    const reset = () => {
      if (activeId !== null) {
        const id = activeId;
        activeId = null;
        if (btn.hasPointerCapture && btn.hasPointerCapture(id)) {
          try { btn.releasePointerCapture(id); } catch {}
        }
      }
    };

    btn.addEventListener('pointerdown', (e) => {
      e.preventDefault();
      if (activeId !== null) return;
      activeId = e.pointerId;
      try { btn.setPointerCapture(activeId); } catch {}
      state[stateKey] = true;
      onSync();
      flushControlPacket(true);
    });

    const release = (e) => {
      if (e.pointerId !== activeId) return;
      activeId = null;
      state[stateKey] = false;
      onSync();
      flushControlPacket(true);
    };

    btn.addEventListener('pointerup', release);
    btn.addEventListener('pointercancel', release);
    btn.addEventListener('lostpointercapture', release);

    controlResets.push(reset);
    return reset;
  }

  setupHoldButton(defendBtn, 'defend', syncDefendBtn);

  estopBtn.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    triggerEstop();
  });

  // ==================== Dynamic PWM Ceiling Controls ====================
  function syncPwmUi() {
    pwmPresetBtn.textContent = `PWM: ${state.maxPwm}`;
    pwmPresetBtn.classList.toggle('pwm-low', state.maxPwm <= 100);
    pwmPresetBtn.classList.toggle('pwm-high', state.maxPwm >= 180);
    pwmDownBtn.disabled = state.maxPwm <= PWM_LIMIT_MIN;
    pwmUpBtn.disabled = state.maxPwm >= PWM_LIMIT_MAX;
  }

  function setMaxPwm(nextValue) {
    const clamped = clamp(Math.round(nextValue), PWM_LIMIT_MIN, PWM_LIMIT_MAX);
    if (clamped === state.maxPwm) return;
    state.maxPwm = clamped;
    syncPwmUi();
    flushControlPacket(true);
  }

  pwmDownBtn.addEventListener('click', () => {
    setMaxPwm(state.maxPwm - PWM_LIMIT_STEP);
  });

  pwmUpBtn.addEventListener('click', () => {
    setMaxPwm(state.maxPwm + PWM_LIMIT_STEP);
  });

  pwmPresetBtn.addEventListener('click', () => {
    const next = PWM_PRESETS.find((val) => val > state.maxPwm);
    setMaxPwm(next !== undefined ? next : PWM_PRESETS[0]);
  });

  syncPwmUi();

  // ==================== Desktop Keyboard Controls (WASD / Arrows + Q/E + F + Shift + PWM) ====================
  const MOVE_KEY_CODES = new Set([
    'KeyW', 'KeyS', 'KeyA', 'KeyD', 'KeyQ', 'KeyE',
    'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'
  ]);

  function applyKeyboardDrive() {
    const y = (pressedKeys.has('KeyW') || pressedKeys.has('ArrowUp') ? 100 : 0)
            - (pressedKeys.has('KeyS') || pressedKeys.has('ArrowDown') ? 100 : 0);
    const x = (pressedKeys.has('KeyD') || pressedKeys.has('ArrowRight') ? 100 : 0)
            - (pressedKeys.has('KeyA') || pressedKeys.has('ArrowLeft') ? 100 : 0);
    const r = (pressedKeys.has('KeyE') ? 100 : 0)
            - (pressedKeys.has('KeyQ') ? 100 : 0);

    state.x = x;
    if (!gyroEnabled) {
      state.y = y;
      state.r = r;
    }
    syncDriveVisuals(state.x, state.y, state.r);
    flushControlPacket(true);
  }

  window.addEventListener('keydown', (e) => {
    if (e.ctrlKey || e.metaKey || e.altKey) return;
    if (e.target && /^(INPUT|TEXTAREA|SELECT)$/.test(e.target.tagName)) return;

    if ((e.code === 'Space' || e.code === 'Escape') && !e.repeat) {
      e.preventDefault();
      triggerEstop();
      return;
    }

    if (calModalOpen) return;

    if (e.code === 'KeyF' && !e.repeat) {
      e.preventDefault();
      lastLocalFireMs = performance.now();
      state.fire = !state.fire;
      syncFireBtn();
      flushControlPacket(true);
      return;
    }

    if ((e.code === 'ShiftLeft' || e.code === 'ShiftRight') && !e.repeat) {
      state.defend = true;
      syncDefendBtn();
      flushControlPacket(true);
      return;
    }

    if (!e.repeat) {
      if (e.code === 'Digit1') { setMaxPwm(PWM_PRESETS[0]); return; }
      if (e.code === 'Digit2') { setMaxPwm(PWM_PRESETS[1]); return; }
      if (e.code === 'Digit3') { setMaxPwm(PWM_PRESETS[2]); return; }
      if (e.code === 'Digit4') { setMaxPwm(PWM_PRESETS[3]); return; }
      if (e.code === 'Minus' || e.code === 'BracketLeft') {
        setMaxPwm(state.maxPwm - PWM_LIMIT_STEP);
        return;
      }
      if (e.code === 'Equal' || e.code === 'BracketRight') {
        setMaxPwm(state.maxPwm + PWM_LIMIT_STEP);
        return;
      }
    }

    if (MOVE_KEY_CODES.has(e.code)) {
      e.preventDefault();
      if (!pressedKeys.has(e.code)) {
        pressedKeys.add(e.code);
        applyKeyboardDrive();
      }
    }
  });

  window.addEventListener('keyup', (e) => {
    if (e.code === 'ShiftLeft' || e.code === 'ShiftRight') {
      if (state.defend) {
        state.defend = false;
        syncDefendBtn();
        flushControlPacket(true);
      }
      return;
    }

    if (MOVE_KEY_CODES.has(e.code) && pressedKeys.has(e.code)) {
      pressedKeys.delete(e.code);
      applyKeyboardDrive();
    }
  });

  // ==================== Control Mode Switch (Slider <-> 360° Joy) ====================
  modeBtn.addEventListener('click', () => {
    if (gyroEnabled) return;
    controlResets.forEach((reset) => reset());
    pressedKeys.clear();

    joyMode = !joyMode;
    modeBtn.textContent = joyMode ? 'MODE: 360° JOY' : 'MODE: SLIDER';
    leftSliderWrap.classList.toggle('hidden', joyMode);
    strafeWrap.classList.toggle('hidden', joyMode);
    joyWrap.classList.toggle('hidden', !joyMode);

    state.x = 0;
    state.y = 0;
    state.r = 0;
    syncDriveVisuals(0, 0, 0);
    flushControlPacket(true);
  });

  // ==================== Gyroscope Controls ====================
  rezeroBtn.addEventListener('click', () => {
    baseTiltX = null;
    baseTiltY = null;
  });

  gyroBtn.addEventListener('click', async () => {
    if (gyroEnabled) {
      disableGyro(true);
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

    controlResets.forEach((reset) => reset());
    pressedKeys.clear();

    // Gyroscope mode uses the slider layout so live tilt feedback maps to Y and R tracks.
    if (joyMode) {
      joyMode = false;
      modeBtn.textContent = 'MODE: SLIDER';
      leftSliderWrap.classList.remove('hidden');
      strafeWrap.classList.remove('hidden');
      joyWrap.classList.add('hidden');
    }

    state.x = 0;
    state.y = 0;
    state.r = 0;
    syncDriveVisuals(0, 0, 0);

    baseTiltX = null;
    baseTiltY = null;
    gyroEnabled = true;
    modeBtn.disabled = true;
    window.addEventListener('devicemotion', handleMotion);
    gyroBtn.textContent = 'GYRO: ON';
    gyroBtn.classList.add('active');
    rezeroBtn.classList.remove('hidden');
    setGyroTouchDisabled(true);
    flushControlPacket(true);
  });

  // ==================== 4-Wheel Calibration Modal & Timed Test Runner ====================
  const TEST_VECTORS = Object.freeze({
    fwd:   { x:  0, y:  1, r:  0, label: '↑ 直線前' },
    bwd:   { x:  0, y: -1, r:  0, label: '↓ 直線後' },
    left:  { x: -1, y:  0, r:  0, label: '← 平移左' },
    right: { x:  1, y:  0, r:  0, label: '→ 平移右' },
    ccw:   { x:  0, y:  0, r: -1, label: '↺ 原地左' },
    cw:    { x:  0, y:  0, r:  1, label: '↻ 原地右' }
  });

  function syncCalibUi() {
    const connected = Boolean(rxChar);
    WHEEL_KEYS.forEach((w) => {
      const gVal = calibState.gain[w];
      const mVal = calibState.minPwm[w];
      const gSlider = calModal.querySelector(`.cal-slider[data-wheel="${w}"][data-field="gain"]`);
      const mSlider = calModal.querySelector(`.cal-slider[data-wheel="${w}"][data-field="minPwm"]`);
      const gText = calModal.querySelector(`[data-val="${w}-gain"]`);
      const mText = calModal.querySelector(`[data-val="${w}-minPwm"]`);
      if (gSlider) gSlider.value = String(gVal);
      if (mSlider) mSlider.value = String(mVal);
      if (gText) gText.textContent = (gVal / 100).toFixed(2);
      if (mText) mText.textContent = String(mVal);
    });

    if (!connected) {
      calSyncBadge.textContent = 'OFFLINE';
      calSyncBadge.className = 'cal-badge offline';
    } else if (calibSyncState === 'saved') {
      calSyncBadge.textContent = 'SAVED TO FLASH ✓';
      calSyncBadge.className = 'cal-badge saved';
    } else if (calibSyncState === 'saving') {
      calSyncBadge.textContent = 'SAVING...';
      calSyncBadge.className = 'cal-badge unsaved';
    } else if (calibSyncState === 'unsaved') {
      calSyncBadge.textContent = 'LIVE (UNSAVED)';
      calSyncBadge.className = 'cal-badge unsaved';
    } else if (calibSyncState === 'syncing') {
      calSyncBadge.textContent = 'SYNCING...';
      calSyncBadge.className = 'cal-badge';
    } else {
      calSyncBadge.textContent = 'SYNCED';
      calSyncBadge.className = 'cal-badge saved';
    }

    calSyncBtn.disabled = !connected;
    calResetBtn.disabled = !connected;
    calSaveBtn.disabled = !connected;
    calTestStopBtn.disabled = !connected && !activeTest;
    testRunBtns.forEach((btn) => {
      btn.disabled = !connected;
    });
  }

  function updateCalibTelemetry(dataView) {
    const cal = decodeCalibTelemetry(dataView);
    if (!cal) return;
    WHEEL_KEYS.forEach((w) => {
      calibState.gain[w] = cal.gain[w];
      calibState.minPwm[w] = cal.minPwm[w];
    });
    if (cal.savedAck) {
      calibSyncState = 'saved';
    } else {
      calibSyncState = cal.inFlash ? 'saved' : 'synced';
    }
    syncCalibUi();
  }

  function pushLiveCalib() {
    if (rxChar) {
      calibSyncState = 'unsaved';
      enqueuePriorityWrite(encodeCalibPacket(CALIB_ACTION.LIVE, calibState), 'cal-live');
    }
    syncCalibUi();
  }

  function adjustWheelField(wheel, field, nextVal) {
    if (field === 'gain') {
      calibState.gain[wheel] = clamp(Math.round(nextVal), CALIB_GAIN_MIN, CALIB_GAIN_MAX);
    } else if (field === 'minPwm') {
      calibState.minPwm[wheel] = clamp(Math.round(nextVal), CALIB_MINPWM_MIN, CALIB_MINPWM_MAX);
    }
    pushLiveCalib();
  }

  function stopTestRun(flush = true) {
    const wasRunning = Boolean(activeTest);
    if (activeTest) {
      clearTimeout(activeTest.timerId);
      clearInterval(activeTest.tickId);
      activeTest = null;
    }
    testRunBtns.forEach((btn) => btn.classList.remove('running'));
    calTestStatus.textContent = 'READY';
    calTestStatus.classList.remove('running');
    if (wasRunning) {
      state.x = 0;
      state.y = 0;
      state.r = 0;
      syncDriveVisuals(0, 0, 0);
      if (flush) flushControlPacket(true);
    }
  }

  function startTestRun(testKey) {
    const vec = TEST_VECTORS[testKey];
    if (!vec || !rxChar) return;

    stopTestRun(false);
    disableGyro(false);
    pressedKeys.clear();
    controlResets.forEach((reset) => reset());

    state.x = Math.round(vec.x * testSpeed);
    state.y = Math.round(vec.y * testSpeed);
    state.r = Math.round(vec.r * testSpeed);
    syncDriveVisuals(state.x, state.y, state.r);
    flushControlPacket(true);

    const endMs = performance.now() + testDurMs;
    testRunBtns.forEach((btn) => {
      btn.classList.toggle('running', btn.dataset.test === testKey);
    });

    const renderCountdown = () => {
      const remSec = Math.max(0, (endMs - performance.now()) / 1000);
      calTestStatus.textContent = `${vec.label} · ${remSec.toFixed(1)}s`;
      calTestStatus.classList.add('running');
    };
    renderCountdown();

    const tickId = setInterval(renderCountdown, 50);
    const timerId = setTimeout(() => {
      stopTestRun(true);
    }, testDurMs);

    activeTest = { key: testKey, label: vec.label, endMs, timerId, tickId };
  }

  function openCalModal() {
    resetAllControls(true);
    calModalOpen = true;
    calModal.classList.remove('hidden');
    tuneBtn.classList.add('active');
    if (rxChar && calibSyncState === 'offline') {
      calibSyncState = 'syncing';
      enqueuePriorityWrite(encodeCalibPacket(CALIB_ACTION.GET, calibState));
    }
    syncCalibUi();
  }

  function closeCalModal() {
    stopTestRun(true);
    calModalOpen = false;
    calModal.classList.add('hidden');
    tuneBtn.classList.remove('active');
  }

  tuneBtn.addEventListener('click', () => {
    if (calModalOpen) closeCalModal();
    else openCalModal();
  });

  calCloseBtn.addEventListener('click', closeCalModal);
  calModal.addEventListener('click', (e) => {
    if (e.target === calModal) closeCalModal();
  });

  calSliders.forEach((slider) => {
    slider.addEventListener('input', () => {
      adjustWheelField(slider.dataset.wheel, slider.dataset.field, Number(slider.value));
    });
  });

  calStepBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      const wheel = btn.dataset.wheel;
      const field = btn.dataset.field;
      const delta = Number(btn.dataset.delta);
      const cur = field === 'gain' ? calibState.gain[wheel] : calibState.minPwm[wheel];
      adjustWheelField(wheel, field, cur + delta);
    });
  });

  quickTrimBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      const mode = btn.dataset.trim;
      const d = { fl: 0, fr: 0, rl: 0, rr: 0 };
      if (mode === 'curve-left') {
        d.fl = 1; d.rl = 1; d.fr = -1; d.rr = -1;
      } else if (mode === 'curve-right') {
        d.fl = -1; d.rl = -1; d.fr = 1; d.rr = 1;
      } else if (mode === 'strafe-front') {
        d.fl = -1; d.fr = -1; d.rl = 1; d.rr = 1;
      } else if (mode === 'strafe-rear') {
        d.fl = 1; d.fr = 1; d.rl = -1; d.rr = -1;
      }
      WHEEL_KEYS.forEach((w) => {
        calibState.gain[w] = clamp(calibState.gain[w] + d[w], CALIB_GAIN_MIN, CALIB_GAIN_MAX);
      });
      pushLiveCalib();
    });
  });

  testSpdBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      testSpeed = Number(btn.dataset.testSpd);
      testSpdBtns.forEach((b) => b.classList.toggle('active', b === btn));
    });
  });

  testDurBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      testDurMs = Number(btn.dataset.testDur);
      testDurBtns.forEach((b) => b.classList.toggle('active', b === btn));
    });
  });

  testRunBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      startTestRun(btn.dataset.test);
    });
  });

  calTestStopBtn.addEventListener('click', () => {
    stopTestRun(true);
  });

  calEstopBtn.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    triggerEstop();
  });

  calSyncBtn.addEventListener('click', () => {
    if (!rxChar) return;
    calibSyncState = 'syncing';
    syncCalibUi();
    enqueuePriorityWrite(encodeCalibPacket(CALIB_ACTION.GET, calibState));
  });

  calResetBtn.addEventListener('click', () => {
    if (!rxChar) return;
    WHEEL_KEYS.forEach((w) => {
      calibState.gain[w] = CALIB_GAIN_DEFAULT;
      calibState.minPwm[w] = CALIB_MINPWM_DEFAULT;
    });
    calibSyncState = 'saving';
    syncCalibUi();
    enqueuePriorityWrite(encodeCalibPacket(CALIB_ACTION.RESET, calibState));
  });

  calSaveBtn.addEventListener('click', () => {
    if (!rxChar) return;
    calibSyncState = 'saving';
    syncCalibUi();
    enqueuePriorityWrite(encodeCalibPacket(CALIB_ACTION.SAVE, calibState));
  });

  syncCalibUi();

  // Check Web Bluetooth availability on startup.
  if (!navigator.bluetooth) {
    setStatus('BLE UNAVAILABLE', 'disconnected');
  }
})();
