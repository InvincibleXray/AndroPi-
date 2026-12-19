/**
 * JavaScript port of the AndroPi ESP32 rover firmware behaviour (protocol 1.2).
 * Sources: config.h, rover_esp32_firmware.ino, sensors/sensor_hub.cpp.
 */

export const CONFIG = Object.freeze({
  FIRMWARE_NAME: 'ANDROPI-ROVER-ESP32',
  FIRMWARE_VERSION: '1.2.0',
  PROTOCOL_VERSION: '1.2',
  SERIAL_RX_BUFFER_SIZE: 256,
  WATCHDOG_TIMEOUT_MS: 1500,
  TELEMETRY_INTERVAL_MS: 100,
  PWM_MIN_THRESHOLD: 45,
  PWM_MAX: 255,
  MAX_LINEAR_VELOCITY: 1.0,
  ROVER_TRACK_WIDTH_M: 0.20,
  TRACK_WIDTH_MIN_M: 0.08,
  TRACK_WIDTH_MAX_M: 0.60,
  MAX_ANGULAR_VELOCITY: 2.0,
  DRIVE_TTL_DEFAULT_MS: 500,
  DRIVE_TTL_MIN_MS: 100,
  DRIVE_TTL_MAX_MS: 1000,
  PIVOT_MIN_PWM_DEFAULT: 100,
  PIVOT_LINEAR_THRESHOLD_MPS: 0.05,
  SLEW_INTERVAL_MS: 20,
  PWM_SLEW_STEP: 25,
  INVERT_LEFT_MOTOR: false,
  INVERT_RIGHT_MOTOR: false,
  SENSOR_POLL_MS: 100,
  SENSOR_PROBE_MS: 2000,
  IMU_POLL_MS: 20,
  SENSOR_READING_MAX_AGE_MS: 300,
  SENSOR_REFLEX_STOP_M: 0.15,
  US_MAX_RANGE_M: 4.0,
  TOF_MAX_VALID_MM: 2000,
  ENC_VERIFY_MIN_PWM: 80,
  ENC_VERIFY_MIN_TICKS: 5,
  ENC_ABSENT_AFTER_MOVING_MS: 1500,
  ENC_IDLE_NOISE_TICKS: 50,
});

const SENSOR_US_FRONT = 0;
const SENSOR_TOF_FRONT = 1;
const SENSOR_ENC = 2;
const SENSOR_IMU_EXT = 3;

const FLOAT_PREFIX_RE = /^[+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?/;
const ULONG_PREFIX_RE = /^\+?\d+/;

function constrain(x, lo, hi) {
  return x < lo ? lo : x > hi ? hi : x;
}

// Matches firmware isFiniteF(): rejects NaN and values outside +/-3e38.
function isFiniteF(x) {
  return typeof x === 'number' && x === x && x <= 3.0e38 && x >= -3.0e38;
}

// C roundf(): halves away from zero.
function roundf(x) {
  return x >= 0 ? Math.floor(x + 0.5) : Math.ceil(x - 0.5);
}

// One acceleration-limited step from applied toward target (signed PWM).
function slewToward(applied, target) {
  if (applied === target) return applied;
  if ((applied > 0 && target < 0) || (applied < 0 && target > 0)) return 0;
  if (Math.abs(target) < Math.abs(applied)) return target;
  let next = target > applied ? applied + CONFIG.PWM_SLEW_STEP : applied - CONFIG.PWM_SLEW_STEP;
  if ((target > applied && next > target) || (target < applied && next < target)) next = target;
  return next;
}

function skipHorizSpace(str, idx) {
  while (idx < str.length && (str[idx] === ' ' || str[idx] === '\t')) idx++;
  return idx;
}

function findValueAfterKey(str, key) {
  const pattern = `"${key}"`;
  const keyIdx = str.indexOf(pattern);
  if (keyIdx < 0) return -1;
  const colonIdx = str.indexOf(':', keyIdx + pattern.length);
  return colonIdx < 0 ? -1 : colonIdx + 1;
}

function extractJsonFloat(str, key) {
  const start = findValueAfterKey(str, key);
  if (start < 0) return null;
  const i = skipHorizSpace(str, start);
  const match = FLOAT_PREFIX_RE.exec(str.slice(i));
  return match ? Number(match[0]) : null;
}

function extractJsonULong(str, key) {
  const start = findValueAfterKey(str, key);
  if (start < 0) return null;
  const i = skipHorizSpace(str, start);
  if (str[i] === '-') return null;
  const match = ULONG_PREFIX_RE.exec(str.slice(i));
  if (!match) return null;
  return Math.min(Number(match[0]), 0xffffffff);
}

function extractJsonString(str, key) {
  const start = findValueAfterKey(str, key);
  if (start < 0) return null;
  const q1 = str.indexOf('"', start);
  if (q1 < 0) return null;
  const q2 = str.indexOf('"', q1 + 1);
  if (q2 <= q1) return null;
  return str.slice(q1 + 1, q2);
}

function extractJsonBool(str, key) {
  const start = findValueAfterKey(str, key);
  if (start < 0) return null;
  let i = start;
  while (i < str.length && str[i] === ' ') i++;
  if (str.startsWith('true', i)) return true;
  if (str.startsWith('false', i)) return false;
  const f = extractJsonFloat(str, key);
  return f !== null ? f !== 0 : null;
}

function extractCommandName(str) {
  let cmdIdx = str.indexOf('"command"');
  if (cmdIdx < 0) cmdIdx = str.indexOf('"type"');
  if (cmdIdx < 0) cmdIdx = str.indexOf('"cmd"');
  if (cmdIdx < 0) return '';
  const colonIdx = str.indexOf(':', cmdIdx);
  if (colonIdx < 0) return '';
  const quoteStart = str.indexOf('"', colonIdx + 1);
  if (quoteStart < 0) return '';
  const quoteEnd = str.indexOf('"', quoteStart + 1);
  if (quoteEnd <= quoteStart) return '';
  return str.slice(quoteStart + 1, quoteEnd).toUpperCase();
}

export class FirmwareSim {
  constructor({ now = 0, enabledSensors = [] } = {}) {
    // Rover & motor control state
    this._roverState = 'IDLE';
    this._estopLatched = false;
    this._runtimeTrackWidthM = CONFIG.ROVER_TRACK_WIDTH_M;
    this._runtimePivotMinPwm = CONFIG.PIVOT_MIN_PWM_DEFAULT;

    this._driveTtlActive = false;
    this._driveLastRefreshMs = 0;
    this._driveTtlMs = CONFIG.DRIVE_TTL_DEFAULT_MS;

    this._targetPwmL = 0;
    this._targetPwmR = 0;
    this._appliedPwmL = 0;
    this._appliedPwmR = 0;
    this._outputDutyL = 0;
    this._outputDutyR = 0;
    this._lastSlewMs = now;

    this._lastAppliedSeq = 0;
    this._currentTargetSpeed = 0.5;
    this._currentLinearVelocity = 0;
    this._currentAngularVelocity = 0;

    this._lastCommandTimeMs = now;
    this._lastTelemetryTimeMs = now;

    // TCP transport state
    this._connected = false;
    this._wifiRxBuffer = '';

    // Sensor hub state (firmware order: us_front, tof_front, enc, imu_ext)
    this._sensors = [
      { id: 'us_front', kind: 'ULTRASONIC', status: 'ABSENT', enabled: false },
      { id: 'tof_front', kind: 'TOF', status: 'ABSENT', enabled: false },
      { id: 'enc', kind: 'WHEEL_ENCODER', status: 'UNVERIFIED', enabled: false },
      { id: 'imu_ext', kind: 'IMU', status: 'ABSENT', enabled: false },
    ];
    this._capsDirty = true;

    // Probe timers offset so the first tick probes immediately, matching sensorHubBegin().
    const initialProbeMs = now - CONFIG.SENSOR_PROBE_MS - 1;
    this._usLastM = -1;
    this._usLastValidMs = null;
    this._usLastPollMs = initialProbeMs;
    this._usNoResponse = 0;

    this._tofLastM = -1;
    this._tofLastValidMs = null;
    this._tofLastPollMs = initialProbeMs;
    this._tofStarted = false;
    this._tofMisses = 0;

    this._encTicksL = 0;
    this._encTicksR = 0;
    this._encAttached = false;
    this._encLastCheckMs = null;
    this._encWinStartL = 0;
    this._encWinStartR = 0;
    this._encPhaseMs = 0;
    this._encWasMoving = false;
    this._encWasIdle = true;

    this._imuPitch = 0;
    this._imuRoll = 0;
    this._imuAx = 0;
    this._imuAy = 0;
    this._imuAz = 1;
    this._imuLastValidMs = null;
    this._imuLastPollMs = initialProbeMs;
    this._imuFails = 0;

    for (const id of enabledSensors) {
      if (typeof id === 'string') this._sensorHubSetEnabled(id, true);
    }
    this._capsDirty = true;
  }

  connect(_now) {
    this._connected = true;
    this._wifiRxBuffer = '';
    this._sensorHubRequestCaps();
  }

  disconnect(_now) {
    this._connected = false;
    this._wifiRxBuffer = '';
    this._stopMotors();
  }

  receive(text, now) {
    if (!this._connected || typeof text !== 'string') return;
    const maxLen = CONFIG.SERIAL_RX_BUFFER_SIZE - 1;
    for (let i = 0; i < text.length; i++) {
      const c = text[i];
      if (c === '\n' || c === '\r') {
        if (this._wifiRxBuffer.length > 0) {
          const line = this._wifiRxBuffer;
          this._wifiRxBuffer = '';
          this._processCommand(line, now);
        }
      } else if (this._wifiRxBuffer.length < maxLen) {
        this._wifiRxBuffer += c;
      } else {
        // Buffer overflow protection: discard the over-long line.
        this._wifiRxBuffer = '';
      }
    }
  }

  tick(now, readings = {}) {
    const safeReadings = readings ?? {};

    // 1. Watchdog & DRIVE ttl expiry
    this._checkWatchdog(now);
    this._checkDriveTtl(now);

    // 5b. Motor acceleration slew
    this._serviceMotorSlew(now);

    // 6. Optional sensors
    this._sensorHubService(now, safeReadings);

    // 6b. Front obstacle reflex: refuse forward motion, allow reverse/turn
    if (this._currentLinearVelocity > 0 && this._sensorHubFrontBlocked(now)) {
      this._applyMotion(0, this._currentAngularVelocity, now);
    }

    const out = [];

    // 6c. CAPS when dirty (stays pending while disconnected)
    if (this._connected && this._sensorHubTakeCapsDirty()) {
      out.push(this._sensorHubFormatCaps());
    }

    // 7. 10 Hz telemetry
    if (now - this._lastTelemetryTimeMs >= CONFIG.TELEMETRY_INTERVAL_MS) {
      this._lastTelemetryTimeMs = now;
      if (this._connected) {
        out.push(this._transmitTelemetry(now));
      }
    }

    return out;
  }

  get state() {
    return {
      roverState: this._roverState,
      dutyL: this._outputDutyL,
      dutyR: this._outputDutyR,
      estopLatched: this._estopLatched,
      lastSeq: this._lastAppliedSeq,
      connected: this._connected,
      trackWidthM: this._runtimeTrackWidthM,
      pivotMinPwm: this._runtimePivotMinPwm,
      sensors: this._sensors.map((s) => ({
        id: s.id,
        kind: s.kind,
        status: s.status,
        enabled: s.enabled,
      })),
    };
  }

  // --------------------------------------------------------------------------
  // Motor control & failsafes
  // --------------------------------------------------------------------------

  _setMotorOutputs(leftPwm, rightPwm, leftFwd, rightFwd) {
    if (CONFIG.INVERT_LEFT_MOTOR) leftFwd = !leftFwd;
    if (CONFIG.INVERT_RIGHT_MOTOR) rightFwd = !rightFwd;

    if (leftPwm > 0 && leftPwm < CONFIG.PWM_MIN_THRESHOLD) leftPwm = CONFIG.PWM_MIN_THRESHOLD;
    if (rightPwm > 0 && rightPwm < CONFIG.PWM_MIN_THRESHOLD) rightPwm = CONFIG.PWM_MIN_THRESHOLD;

    leftPwm = constrain(leftPwm, 0, CONFIG.PWM_MAX);
    rightPwm = constrain(rightPwm, 0, CONFIG.PWM_MAX);

    this._outputDutyL = leftPwm === 0 ? 0 : (leftFwd !== CONFIG.INVERT_LEFT_MOTOR ? 1 : -1) * leftPwm;
    this._outputDutyR = rightPwm === 0 ? 0 : (rightFwd !== CONFIG.INVERT_RIGHT_MOTOR ? 1 : -1) * rightPwm;
  }

  _applyMotion(linearMps, angularRadS, now) {
    if (this._estopLatched || !isFiniteF(linearMps) || !isFiniteF(angularRadS)) {
      this._stopMotors();
      return;
    }

    linearMps = constrain(linearMps, -CONFIG.MAX_LINEAR_VELOCITY, CONFIG.MAX_LINEAR_VELOCITY);
    angularRadS = constrain(angularRadS, -CONFIG.MAX_ANGULAR_VELOCITY, CONFIG.MAX_ANGULAR_VELOCITY);

    if (linearMps > 0 && this._sensorHubFrontBlocked(now)) {
      linearMps = 0;
    }
    this._currentLinearVelocity = linearMps;
    this._currentAngularVelocity = angularRadS;

    if (Math.abs(linearMps) < 0.01 && Math.abs(angularRadS) < 0.01) {
      this._stopMotors();
      return;
    }

    const halfTrack = this._runtimeTrackWidthM / 2;
    let vL = linearMps - angularRadS * halfTrack;
    let vR = linearMps + angularRadS * halfTrack;

    const maxMag = Math.max(Math.abs(vL), Math.abs(vR));
    if (maxMag > CONFIG.MAX_LINEAR_VELOCITY) {
      const scale = CONFIG.MAX_LINEAR_VELOCITY / maxMag;
      vL *= scale;
      vR *= scale;
    }

    let leftPwm = roundf((Math.abs(vL) / CONFIG.MAX_LINEAR_VELOCITY) * CONFIG.PWM_MAX);
    let rightPwm = roundf((Math.abs(vR) / CONFIG.MAX_LINEAR_VELOCITY) * CONFIG.PWM_MAX);
    leftPwm = constrain(leftPwm, 0, CONFIG.PWM_MAX);
    rightPwm = constrain(rightPwm, 0, CONFIG.PWM_MAX);

    const pivotTurn =
      Math.abs(linearMps) < CONFIG.PIVOT_LINEAR_THRESHOLD_MPS && Math.abs(angularRadS) >= 0.01;
    if (pivotTurn) {
      if (leftPwm > 0 && leftPwm < this._runtimePivotMinPwm) leftPwm = this._runtimePivotMinPwm;
      if (rightPwm > 0 && rightPwm < this._runtimePivotMinPwm) rightPwm = this._runtimePivotMinPwm;
    }

    this._targetPwmL = leftPwm === 0 ? 0 : vL >= 0 ? leftPwm : -leftPwm;
    this._targetPwmR = rightPwm === 0 ? 0 : vR >= 0 ? rightPwm : -rightPwm;
    this._roverState = 'RUNNING';
  }

  _serviceMotorSlew(now) {
    if (this._roverState !== 'RUNNING') return;
    if (now - this._lastSlewMs < CONFIG.SLEW_INTERVAL_MS) return;
    this._lastSlewMs = now;

    const nextL = slewToward(this._appliedPwmL, this._targetPwmL);
    const nextR = slewToward(this._appliedPwmR, this._targetPwmR);
    if (nextL === this._appliedPwmL && nextR === this._appliedPwmR) return;
    this._appliedPwmL = nextL;
    this._appliedPwmR = nextR;
    this._setMotorOutputs(Math.abs(nextL), Math.abs(nextR), nextL >= 0, nextR >= 0);
  }

  _stopMotors() {
    this._roverState = 'STOPPED';
    this._currentLinearVelocity = 0;
    this._currentAngularVelocity = 0;
    this._targetPwmL = 0;
    this._targetPwmR = 0;
    this._appliedPwmL = 0;
    this._appliedPwmR = 0;
    this._outputDutyL = 0;
    this._outputDutyR = 0;
    this._driveTtlActive = false;
  }

  _checkWatchdog(now) {
    if (this._roverState === 'RUNNING' && now - this._lastCommandTimeMs > CONFIG.WATCHDOG_TIMEOUT_MS) {
      this._stopMotors();
    }
  }

  _checkDriveTtl(now) {
    if (!this._driveTtlActive) return;
    if (now - this._driveLastRefreshMs > this._driveTtlMs) {
      this._stopMotors();
    }
  }

  // --------------------------------------------------------------------------
  // Command parser
  // --------------------------------------------------------------------------

  _refuseMotionIfLatched() {
    if (!this._estopLatched) return false;
    this._stopMotors();
    return true;
  }

  _processCommand(line, now) {
    if (!line || line.length === 0) return false;
    const str = line.trim();
    const cmdName = extractCommandName(str);

    let cmdValue = extractJsonFloat(str, 'value');
    if (cmdValue === null) cmdValue = extractJsonFloat(str, 'val');
    if (cmdValue === null || !isFiniteF(cmdValue)) cmdValue = 0;

    const frameSeq = extractJsonULong(str, 'seq');
    const hasSeq = frameSeq !== null;

    if (cmdName.length === 0) return false;

    this._lastCommandTimeMs = now;

    // Priority 1: immediate stop & clear
    if (cmdName === 'EMERGENCY_STOP' || cmdName === 'ESTOP') {
      this._estopLatched = true;
      this._stopMotors();
      if (hasSeq) this._lastAppliedSeq = frameSeq;
      return true;
    }

    if (cmdName === 'STOP') {
      this._stopMotors();
      if (hasSeq) this._lastAppliedSeq = frameSeq;
      return true;
    }

    if (cmdName === 'CLEAR_ESTOP' || cmdName === 'RESUME') {
      this._estopLatched = false;
      // Mirrors firmware order: stopMotors() sets roverState to STOPPED.
      this._roverState = 'IDLE';
      this._stopMotors();
      if (hasSeq) this._lastAppliedSeq = frameSeq;
      return true;
    }

    // Priority 2: continuous DRIVE (protocol 1.1)
    if (cmdName === 'DRIVE') {
      const vRaw = extractJsonFloat(str, 'v');
      const wRaw = extractJsonFloat(str, 'w');
      const hasV = vRaw !== null;
      const hasW = wRaw !== null;
      const v = hasV ? vRaw : 0;
      const w = hasW ? wRaw : 0;
      if ((!hasV && !hasW) || !isFiniteF(v) || !isFiniteF(w)) {
        this._stopMotors();
        return false;
      }
      if (this._refuseMotionIfLatched()) return true;

      let ttl = CONFIG.DRIVE_TTL_DEFAULT_MS;
      const ttlRaw = extractJsonFloat(str, 'ttl_ms');
      if (ttlRaw !== null && isFiniteF(ttlRaw)) {
        ttl = Math.trunc(constrain(ttlRaw, CONFIG.DRIVE_TTL_MIN_MS, CONFIG.DRIVE_TTL_MAX_MS));
      }

      this._applyMotion(v, w, now);
      if (this._roverState === 'RUNNING') {
        this._driveTtlActive = true;
        this._driveTtlMs = ttl;
        this._driveLastRefreshMs = now;
      }
      if (hasSeq) this._lastAppliedSeq = frameSeq;
      return true;
    }

    // Priority 2b: runtime configuration (protocol 1.1)
    if (cmdName === 'CONFIG') {
      const trackWidth = extractJsonFloat(str, 'track_width');
      if (trackWidth !== null && isFiniteF(trackWidth)) {
        this._runtimeTrackWidthM = constrain(
          trackWidth,
          CONFIG.TRACK_WIDTH_MIN_M,
          CONFIG.TRACK_WIDTH_MAX_M,
        );
      }
      const pivotPwm = extractJsonFloat(str, 'pivot_min_pwm');
      if (pivotPwm !== null && isFiniteF(pivotPwm)) {
        this._runtimePivotMinPwm = constrain(
          roundf(pivotPwm),
          CONFIG.PWM_MIN_THRESHOLD,
          CONFIG.PWM_MAX,
        );
      }
      if (hasSeq) this._lastAppliedSeq = frameSeq;
      return true;
    }

    // Priority 3: speed configuration & legacy teleoperation (protocol 1.0)
    if (cmdName === 'SET_SPEED' || cmdName === 'SPEED') {
      if (cmdValue > 0) {
        this._currentTargetSpeed = constrain(cmdValue, 0.05, CONFIG.MAX_LINEAR_VELOCITY);
      }
      return true;
    }

    if (cmdName === 'MOVE_FORWARD' || cmdName === 'FORWARD') {
      if (this._refuseMotionIfLatched()) return true;
      const spd = cmdValue > 0.01 ? cmdValue : this._currentTargetSpeed;
      this._driveTtlActive = false;
      this._applyMotion(spd, 0, now);
      if (hasSeq) this._lastAppliedSeq = frameSeq;
      return true;
    }

    if (cmdName === 'MOVE_BACKWARD' || cmdName === 'BACKWARD' || cmdName === 'REVERSE') {
      if (this._refuseMotionIfLatched()) return true;
      const spd = Math.abs(cmdValue) > 0.01 ? -Math.abs(cmdValue) : -this._currentTargetSpeed;
      this._driveTtlActive = false;
      this._applyMotion(spd, 0, now);
      if (hasSeq) this._lastAppliedSeq = frameSeq;
      return true;
    }

    if (cmdName === 'TURN_LEFT' || cmdName === 'LEFT') {
      if (this._refuseMotionIfLatched()) return true;
      this._driveTtlActive = false;
      this._applyMotion(0, 0.8, now);
      if (hasSeq) this._lastAppliedSeq = frameSeq;
      return true;
    }

    if (cmdName === 'TURN_RIGHT' || cmdName === 'RIGHT') {
      if (this._refuseMotionIfLatched()) return true;
      this._driveTtlActive = false;
      this._applyMotion(0, -0.8, now);
      if (hasSeq) this._lastAppliedSeq = frameSeq;
      return true;
    }

    if (cmdName === 'STEER') {
      if (this._refuseMotionIfLatched()) return true;
      this._driveTtlActive = false;
      this._applyMotion(this._currentLinearVelocity, cmdValue, now);
      if (hasSeq) this._lastAppliedSeq = frameSeq;
      return true;
    }

    // Protocol 1.2: sensor capabilities
    if (cmdName === 'GET_CAPS') {
      this._sensorHubRequestCaps();
      return true;
    }

    if (cmdName === 'SENSOR_ENABLE') {
      const sensorId = extractJsonString(str, 'id');
      const on = extractJsonBool(str, 'on');
      if (sensorId === null || on === null) return false;
      return this._sensorHubSetEnabled(sensorId, on);
    }

    if (cmdName === 'PING' || cmdName === 'HEARTBEAT') {
      return true;
    }

    return false;
  }

  // --------------------------------------------------------------------------
  // Sensor hub (sensors/sensor_hub.cpp)
  // --------------------------------------------------------------------------

  _setStatus(index, status) {
    if (this._sensors[index].status === status) return;
    this._sensors[index].status = status;
    this._capsDirty = true;
  }

  _freshValid(lastValidMs, now) {
    return lastValidMs !== null && now - lastValidMs <= CONFIG.SENSOR_READING_MAX_AGE_MS;
  }

  _serviceUltrasonic(now, readings) {
    const s = this._sensors[SENSOR_US_FRONT];
    const active = s.enabled && s.status === 'ONLINE';
    const period = active ? CONFIG.SENSOR_POLL_MS : CONFIG.SENSOR_PROBE_MS;
    if (now - this._usLastPollMs < period) return;
    this._usLastPollMs = now;

    const sample = readings.us;
    if (sample == null) {
      if (this._usNoResponse < 255) this._usNoResponse++;
      if (this._usNoResponse >= 3) this._setStatus(SENSOR_US_FRONT, 'ABSENT');
      return;
    }

    this._usNoResponse = 0;
    this._setStatus(SENSOR_US_FRONT, 'ONLINE');
    const m = sample.m;
    if (typeof m === 'number' && isFiniteF(m) && m >= 0.02 && m <= CONFIG.US_MAX_RANGE_M) {
      this._usLastM = m;
      this._usLastValidMs = now;
    }
  }

  _serviceTof(now, readings) {
    const s = this._sensors[SENSOR_TOF_FRONT];
    const active = s.enabled && s.status === 'ONLINE';
    const period = active ? CONFIG.SENSOR_POLL_MS : CONFIG.SENSOR_PROBE_MS;
    if (now - this._tofLastPollMs < period) return;
    this._tofLastPollMs = now;

    const sample = readings.tof;
    if (!this._tofStarted) {
      if (sample == null) {
        this._setStatus(SENSOR_TOF_FRONT, 'ABSENT');
        return;
      }
      this._tofStarted = true;
      this._tofMisses = 0;
      this._setStatus(SENSOR_TOF_FRONT, 'ONLINE');
      return;
    }

    if (!active) {
      if (sample == null) {
        this._tofStarted = false;
        this._setStatus(SENSOR_TOF_FRONT, 'ABSENT');
      }
      return;
    }

    if (sample == null) {
      if (++this._tofMisses >= 3) {
        this._tofStarted = false;
        this._setStatus(SENSOR_TOF_FRONT, 'ABSENT');
      }
      return;
    }

    this._tofMisses = 0;
    const m = sample.m;
    if (typeof m === 'number' && isFiniteF(m)) {
      const mm = m * 1000;
      if (mm >= 20 && mm < CONFIG.TOF_MAX_VALID_MM) {
        this._tofLastM = m;
        this._tofLastValidMs = now;
      }
    }
  }

  _encRestartWindow() {
    this._encWinStartL = this._encTicksL;
    this._encWinStartR = this._encTicksR;
    this._encPhaseMs = 0;
  }

  _encAttach(readings) {
    if (this._encAttached) return;
    if (readings.enc != null) {
      this._encTicksL = Math.trunc(readings.enc.l);
      this._encTicksR = Math.trunc(readings.enc.r);
    }
    this._encAttached = true;
    this._encWasMoving = false;
    this._encWasIdle = true;
    this._encRestartWindow();
    this._setStatus(SENSOR_ENC, 'UNVERIFIED');
  }

  _encDetach() {
    if (!this._encAttached) return;
    this._encAttached = false;
  }

  _serviceEncoder(now, pwmL, pwmR, readings) {
    const s = this._sensors[SENSOR_ENC];
    if (!s.enabled) {
      this._encDetach();
      if (s.status !== 'FAULT') this._setStatus(SENSOR_ENC, 'UNVERIFIED');
      return;
    }
    if (s.status === 'FAULT') return;
    this._encAttach(readings);

    if (readings.enc != null) {
      this._encTicksL = Math.trunc(readings.enc.l);
      this._encTicksR = Math.trunc(readings.enc.r);
    }

    if (this._encLastCheckMs !== null && now - this._encLastCheckMs < CONFIG.SENSOR_POLL_MS) return;
    const dt = this._encLastCheckMs === null ? CONFIG.SENSOR_POLL_MS : now - this._encLastCheckMs;
    this._encLastCheckMs = now;

    const moving = Math.abs(pwmL) >= CONFIG.ENC_VERIFY_MIN_PWM || Math.abs(pwmR) >= CONFIG.ENC_VERIFY_MIN_PWM;
    const idle = pwmL === 0 && pwmR === 0;
    if (moving !== this._encWasMoving || idle !== this._encWasIdle) {
      this._encWasMoving = moving;
      this._encWasIdle = idle;
      this._encRestartWindow();
    }
    this._encPhaseMs += dt;
    const dL = this._encTicksL - this._encWinStartL;
    const dR = this._encTicksR - this._encWinStartR;

    if (moving) {
      if (Math.abs(dL) >= CONFIG.ENC_VERIFY_MIN_TICKS && Math.abs(dR) >= CONFIG.ENC_VERIFY_MIN_TICKS) {
        this._setStatus(SENSOR_ENC, 'ONLINE');
      } else if (
        this._encPhaseMs >= CONFIG.ENC_ABSENT_AFTER_MOVING_MS &&
        dL === 0 &&
        dR === 0 &&
        s.status !== 'ONLINE'
      ) {
        this._setStatus(SENSOR_ENC, 'ABSENT');
      }
      if (this._encPhaseMs >= 2000) this._encRestartWindow();
    } else if (idle) {
      if (this._encPhaseMs >= 500 && this._encPhaseMs - dt < 500) {
        // Coasting is over: start counting noise from here.
        this._encWinStartL = this._encTicksL;
        this._encWinStartR = this._encTicksR;
      } else if (this._encPhaseMs >= 1500) {
        if (Math.abs(dL) + Math.abs(dR) > CONFIG.ENC_IDLE_NOISE_TICKS) {
          this._encDetach();
          this._setStatus(SENSOR_ENC, 'FAULT');
          return;
        }
        this._encRestartWindow();
        this._encPhaseMs = 500;
      }
    }
  }

  _serviceImu(now, readings) {
    const s = this._sensors[SENSOR_IMU_EXT];
    const online = s.status === 'ONLINE';
    const period = online ? CONFIG.IMU_POLL_MS : CONFIG.SENSOR_PROBE_MS;
    if (now - this._imuLastPollMs < period) return;
    this._imuLastPollMs = now;

    const sample = readings.imu;
    if (!online) {
      if (sample != null) {
        this._imuFails = 0;
        this._setStatus(SENSOR_IMU_EXT, 'ONLINE');
      } else {
        this._setStatus(SENSOR_IMU_EXT, 'ABSENT');
      }
      return;
    }

    if (!s.enabled) {
      if (sample == null) this._setStatus(SENSOR_IMU_EXT, 'ABSENT');
      return;
    }

    if (sample != null) {
      this._imuFails = 0;
      this._imuPitch = sample.pitch;
      this._imuRoll = sample.roll;
      this._imuAx = sample.ax;
      this._imuAy = sample.ay;
      this._imuAz = sample.az;
      this._imuLastValidMs = now;
    } else if (++this._imuFails >= 5) {
      this._setStatus(SENSOR_IMU_EXT, 'ABSENT');
    }
  }

  _sensorHubService(now, readings) {
    this._serviceUltrasonic(now, readings);
    this._serviceTof(now, readings);
    this._serviceEncoder(now, this._appliedPwmL, this._appliedPwmR, readings);
    this._serviceImu(now, readings);
  }

  _sensorHubFrontBlocked(now) {
    const us = this._sensors[SENSOR_US_FRONT];
    const tf = this._sensors[SENSOR_TOF_FRONT];
    const usClose =
      us.enabled &&
      us.status === 'ONLINE' &&
      this._freshValid(this._usLastValidMs, now) &&
      this._usLastM < CONFIG.SENSOR_REFLEX_STOP_M;
    const tofClose =
      tf.enabled &&
      tf.status === 'ONLINE' &&
      this._freshValid(this._tofLastValidMs, now) &&
      this._tofLastM < CONFIG.SENSOR_REFLEX_STOP_M;
    return usClose || tofClose;
  }

  _sensorHubRequestCaps() {
    this._capsDirty = true;
  }

  _sensorHubTakeCapsDirty() {
    const d = this._capsDirty;
    this._capsDirty = false;
    return d;
  }

  _sensorHubSetEnabled(id, on) {
    const lower = id.toLowerCase();
    for (let i = 0; i < this._sensors.length; i++) {
      const s = this._sensors[i];
      if (s.id.toLowerCase() === lower) {
        if (s.enabled !== on) {
          s.enabled = on;
          if (i === SENSOR_ENC && on && s.status === 'FAULT') {
            s.status = 'UNVERIFIED';
          }
        }
        this._capsDirty = true;
        return true;
      }
    }
    return false;
  }

  _sensorHubFormatCaps() {
    const list = this._sensors
      .map(
        (s) =>
          `{"id":"${s.id}","kind":"${s.kind}","status":"${s.status}","enabled":${s.enabled ? 'true' : 'false'}}`,
      )
      .join(',');
    return `{"type":"CAPS","fw":"${CONFIG.FIRMWARE_VERSION}","proto":"${CONFIG.PROTOCOL_VERSION}","reflex_stop_m":${CONFIG.SENSOR_REFLEX_STOP_M.toFixed(2)},"sim":true,"sensors":[${list}]}`;
  }

  _transmitTelemetry(now) {
    let line =
      `{"uptime_ms":${Math.trunc(now)}` +
      `,"estop":false` +
      `,"estop_latched":${this._estopLatched ? 'true' : 'false'}` +
      `,"seq":${this._lastAppliedSeq}` +
      `,"pwm_l":${this._outputDutyL}` +
      `,"pwm_r":${this._outputDutyR}` +
      `,"sim":true`;

    const us = this._sensors[SENSOR_US_FRONT];
    if (us.enabled && us.status === 'ONLINE' && this._freshValid(this._usLastValidMs, now)) {
      line += `,"ultrasonic_front":${this._usLastM.toFixed(2)}`;
    }

    const tf = this._sensors[SENSOR_TOF_FRONT];
    if (tf.enabled && tf.status === 'ONLINE' && this._freshValid(this._tofLastValidMs, now)) {
      line += `,"tof_front":${this._tofLastM.toFixed(3)}`;
    }

    const en = this._sensors[SENSOR_ENC];
    if (en.enabled && this._encAttached && en.status !== 'FAULT' && en.status !== 'ABSENT') {
      line += `,"enc_l":${this._encTicksL},"enc_r":${this._encTicksR},"enc_ok":${en.status === 'ONLINE' ? 'true' : 'false'}`;
    }

    const im = this._sensors[SENSOR_IMU_EXT];
    if (
      im.enabled &&
      im.status === 'ONLINE' &&
      this._freshValid(this._imuLastValidMs, now) &&
      Number.isFinite(this._imuPitch) &&
      Number.isFinite(this._imuRoll)
    ) {
      line +=
        `,"imu_pitch":${this._imuPitch.toFixed(1)}` +
        `,"imu_roll":${this._imuRoll.toFixed(1)}` +
        `,"imu_ax":${this._imuAx.toFixed(2)}` +
        `,"imu_ay":${this._imuAy.toFixed(2)}` +
        `,"imu_az":${this._imuAz.toFixed(2)}`;
    }

    return line + '}';
  }
}
