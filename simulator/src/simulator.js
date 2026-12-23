import { buildBelief, parseBelief } from './belief.js';
import { CAM_HEIGHT_M, MOUNT_LIMITS, MOUNT_PITCH_DEG, CAM_AHEAD_M } from './cameraLink.js';
import { CONDITION_IDS, Person, SHAKE_LIMITS, shakeAt, STILL } from './conditions.js';
import { FirmwareSim } from './firmware.js';
import { hitsObstacle, RoverPhysics, ROBOT } from './physics.js';
import { createWorld, ROOMS } from './world.js';

const TICK_MS = 5;
const DEFAULT_ENABLED_SENSORS = ['us_front', 'imu_ext'];
const DROPPED_BOX_SIZE = 0.25;
const DROPPED_BOX_HEIGHT = 0.3;
const DROPPED_BOX_OFFSET = ROBOT.sensorOffset + 0.6;
const MAX_COMMANDS = 8;
const MAX_COMMAND_CHARS = 255;
const POSE_HISTORY_INTERVAL_MS = 50;
const POSE_HISTORY_WINDOW_MS = 120_000;
const ACCEL_WINDOW_MS = 50;
const ACCEL_HISTORY_MS = 150;
const STOP_CMD = '\n{"command":"STOP"}\n';

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

function boxOverlapsBox(ax, ay, aw, ad, b) {
  return Math.abs(ax - b.x) < (aw + b.w) / 2 && Math.abs(ay - b.y) < (ad + b.d) / 2;
}

function boxOverlapsCircle(bx, by, bw, bd, cx, cy, r) {
  const px = clamp(cx, bx - bw / 2, bx + bw / 2);
  const py = clamp(cy, by - bd / 2, by + bd / 2);
  const dx = cx - px;
  const dy = cy - py;
  return dx * dx + dy * dy < r * r;
}

export class Simulator {
  constructor({ enabledSensors = DEFAULT_ENABLED_SENSORS } = {}) {
    this.now = 0;
    this._accumMs = 0;
    this._room = 'living';
    this._world = createWorld(this._room);
    this.physics = new RoverPhysics(this._world);
    this.firmware = new FirmwareSim({ now: 0, enabledSensors });
    this._link = { connected: false, remote: null, blocked: false };
    this._app = { connected: false, remote: null };
    this._faults = { us_front: false, tof_front: false, enc: false, imu_ext: false };
    this._conditions = Object.fromEntries(CONDITION_IDS.map((id) => [id, false]));
    this._mount = { heightM: CAM_HEIGHT_M, pitchDeg: MOUNT_PITCH_DEG, aheadM: CAM_AHEAD_M };
    this._shakeStrength = 1;
    this._person = null;
    this._commands = [];
    this._cmdBuffer = '';
    this._dropSeq = 0;
    this.run = 1;
    this.appStatsProvider = null;
    this.addresses = [];
    this.tcpPort = null;
    this._resetHistory();
  }

  _resetHistory() {
    const t = Math.trunc(this.now);
    this._pathLength = 0;
    this._lastPoseSampleMs = t;
    this._poseHistory = [
      {
        t,
        x: this.physics.pose.x,
        y: this.physics.pose.y,
        theta: this.physics.pose.theta,
        pathLen: 0,
      },
    ];
    this._vHistory = [{ t, v: this.physics.v }];
    this._anchor = null;
    this._belief = null;
  }

  _recordPose(t) {
    this._lastPoseSampleMs = t;
    this._poseHistory.push({
      t,
      x: this.physics.pose.x,
      y: this.physics.pose.y,
      theta: this.physics.pose.theta,
      pathLen: this._pathLength,
    });
    const cutoff = t - POSE_HISTORY_WINDOW_MS;
    while (this._poseHistory.length > 1 && this._poseHistory[0].t < cutoff) {
      this._poseHistory.shift();
    }
  }

  step(dtMs) {
    if (!(dtMs > 0) || !Number.isFinite(dtMs)) return [];
    this._accumMs += dtMs;
    const out = [];

    while (this._accumMs >= TICK_MS) {
      this._accumMs -= TICK_MS;
      this.now += TICK_MS;
      this._person?.step(TICK_MS / 1000, this.physics.pose, (x, y, r) =>
        !this._world.obstacles.some((o) => o !== this._person.body && hitsObstacle(x, y, r, o)));
      const fw = this.firmware.state;
      const prevX = this.physics.pose.x;
      const prevY = this.physics.pose.y;
      this.physics.step(TICK_MS / 1000, fw.dutyL, fw.dutyR);
      this._pathLength += Math.hypot(this.physics.pose.x - prevX, this.physics.pose.y - prevY);
      const t = Math.trunc(this.now);
      this._vHistory.push({ t, v: this.physics.v });
      while (this._vHistory.length > 1 && t - this._vHistory[0].t > ACCEL_HISTORY_MS) {
        this._vHistory.shift();
      }
      if (t - this._lastPoseSampleMs >= POSE_HISTORY_INTERVAL_MS) {
        this._recordPose(t);
      }
      const lines = this.firmware.tick(this.now, this._readSensors());
      for (const line of lines) out.push(line);
    }

    return out;
  }

  fwdAccel() {
    const t = Math.trunc(this.now);
    const target = t - ACCEL_WINDOW_MS;
    let best = null;
    for (const e of this._vHistory) {
      if (e.t >= t) break;
      if (!best || Math.abs(e.t - target) <= Math.abs(best.t - target)) best = e;
    }
    if (!best) return 0;
    const dtS = (t - best.t) / 1000;
    return dtS > 0 ? (this.physics.v - best.v) / dtS : 0;
  }

  findPose(tMs) {
    const hist = this._poseHistory;
    if (hist.length === 0 || !Number.isFinite(tMs)) return null;
    const first = hist[0];
    const last = hist[hist.length - 1];
    if (tMs < first.t - POSE_HISTORY_INTERVAL_MS || tMs > last.t + POSE_HISTORY_INTERVAL_MS) {
      return null;
    }
    let lo = 0;
    let hi = hist.length - 1;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (hist[mid].t < tMs) lo = mid + 1;
      else hi = mid;
    }
    if (lo > 0 && Math.abs(hist[lo - 1].t - tMs) <= Math.abs(hist[lo].t - tMs)) {
      return hist[lo - 1];
    }
    return hist[lo];
  }

  _readSensors() {
    const readings = {};
    if (!this._faults.us_front) readings.us = { m: this.physics.ultrasonic() };
    if (!this._faults.tof_front) readings.tof = { m: this.physics.tof() };
    if (!this._faults.enc) readings.enc = { l: this.physics.encL, r: this.physics.encR };
    if (!this._faults.imu_ext) readings.imu = { pitch: 0, roll: 0, ax: 0, ay: 0, az: 1 };
    return readings;
  }

  connect(remote = null) {
    this._link.connected = true;
    this._link.remote = remote ?? null;
    this._cmdBuffer = '';
    this.firmware.connect(this.now);
  }

  disconnect() {
    this._link.connected = false;
    this._link.remote = null;
    this._cmdBuffer = '';
    this.firmware.disconnect(this.now);
  }

  cameraConnect(remote = null) {
    this._app.connected = true;
    this._app.remote = remote ?? null;
    this._belief = null;
  }

  cameraDisconnect() {
    this._app.connected = false;
    this._app.remote = null;
    this._belief = null;
  }

  receiveBelief(line, wallMs = Date.now()) {
    if (!this._app.connected) return false;
    const parsed = parseBelief(line);
    if (!parsed || parsed.run !== this.run) return false;

    let anchor;
    // Remember the active anchor so a run longer than 120 s still transforms against it.
    if (this._anchor && this._anchor.run === this.run && this._anchor.originTMs === parsed.originTMs) {
      anchor = this._anchor.pose;
    } else {
      const found = this.findPose(parsed.originTMs);
      if (!found) return false;
      anchor = found;
      this._anchor = { run: this.run, originTMs: parsed.originTMs, pose: found };
    }

    const truth = this.findPose(parsed.tMs);
    if (!truth) return false;
    const travelledM = Math.max(0, truth.pathLen - anchor.pathLen);
    this._belief = {
      run: this.run,
      receivedAtWallMs: wallMs,
      data: buildBelief(parsed, anchor, truth, travelledM, this._world, 0),
    };
    return true;
  }

  receive(text) {
    if (typeof text !== 'string') return;
    this._recordCommands(text);
    this.firmware.receive(text, this.now);
  }

  _recordCommands(text) {
    for (let i = 0; i < text.length; i++) {
      const c = text[i];
      if (c === '\n' || c === '\r') {
        if (this._cmdBuffer.length > 0) {
          this._commands.unshift({ t: Math.trunc(this.now), text: this._cmdBuffer });
          if (this._commands.length > MAX_COMMANDS) this._commands.length = MAX_COMMANDS;
          this._cmdBuffer = '';
        }
      } else if (this._cmdBuffer.length < MAX_COMMAND_CHARS) {
        this._cmdBuffer += c;
      }
    }
  }

  /** Another room; the rover starts anew in it. */
  setRoom(room) {
    if (!Object.hasOwn(ROOMS, room)) return false;
    this._room = room;
    this.reset();
    return true;
  }

  reset() {
    this._world = createWorld(this._room);
    this.physics.world = this._world;
    if (this._person) this._addPerson();
    this.physics.reset();
    this.run += 1;
    this._resetHistory();
    this.firmware.receive(STOP_CMD, this.now);
  }

  _addPerson() {
    this._person = new Person();
    this._world.obstacles.push(this._person.body);
  }

  /** Returns true, false (no such condition) or a text why it is not possible now. */
  setCondition(id, on) {
    if (!Object.hasOwn(this._conditions, id)) return false;
    if (id === 'person' && Boolean(on) !== this._conditions.person) {
      if (on) {
        const { x, y, r } = new Person().body;
        const rover = this.physics.pose;
        if (Math.hypot(x - rover.x, y - rover.y) < r + ROBOT.radius + 0.1 || this._world.obstacles.some((o) => hitsObstacle(x, y, r, o))) {
          return 'No room for the person here. Press Reset first.';
        }
        this._addPerson();
      } else {
        this._world.obstacles = this._world.obstacles.filter((o) => o !== this._person.body);
        this._person = null;
      }
    }
    if (id === 'boMotors') this.physics.boMotors = Boolean(on);
    this._conditions[id] = Boolean(on);
    return true;
  }

  /** Where the phone sits on the rover. The app is told, as if its settings were right. */
  setMount(heightM, pitchDeg, aheadM = this._mount.aheadM) {
    const inside = (v, [lo, hi]) => Number.isFinite(v) && v >= lo && v <= hi;
    if (!inside(heightM, MOUNT_LIMITS.heightM) || !inside(pitchDeg, MOUNT_LIMITS.pitchDeg) || !inside(aheadM, MOUNT_LIMITS.aheadM)) return false;
    this._mount = { heightM, pitchDeg, aheadM };
    return true;
  }

  /** How much the condition "shake" rocks the phone; 1 = about one degree at most. */
  setShakeStrength(strength) {
    if (!Number.isFinite(strength) || strength < SHAKE_LIMITS[0] || strength > SHAKE_LIMITS[1]) return false;
    this._shakeStrength = strength;
    return true;
  }

  dropBox() {
    const s = DROPPED_BOX_SIZE;
    const half = s / 2;
    const x = this.physics.pose.x + DROPPED_BOX_OFFSET * Math.cos(this.physics.pose.theta);
    const y = this.physics.pose.y + DROPPED_BOX_OFFSET * Math.sin(this.physics.pose.theta);

    if (x - half < 0 || x + half > this._world.width || y - half < 0 || y + half > this._world.depth) {
      return false;
    }
    if (boxOverlapsCircle(x, y, s, s, this.physics.pose.x, this.physics.pose.y, ROBOT.radius)) {
      return false;
    }
    for (const o of this._world.obstacles) {
      const blocked =
        o.kind === 'cylinder'
          ? boxOverlapsCircle(x, y, s, s, o.x, o.y, o.r)
          : boxOverlapsBox(x, y, s, s, o);
      if (blocked) return false;
    }

    this._world.obstacles.push({
      id: `dropped-${++this._dropSeq}`,
      kind: 'box',
      label: 'Dropped box',
      x,
      y,
      w: s,
      d: s,
      h: DROPPED_BOX_HEIGHT,
    });
    return true;
  }

  clearBoxes() {
    this._world.obstacles = this._world.obstacles.filter((o) => !o.id.startsWith('dropped-'));
  }

  setLinkBlocked(b) {
    this._link.blocked = Boolean(b);
  }

  setFault(id, b) {
    if (!Object.hasOwn(this._faults, id)) return false;
    this._faults[id] = Boolean(b);
    return true;
  }

  snapshot() {
    const stats = this.appStatsProvider ? this.appStatsProvider() : null;
    let belief = null;
    if (this._app.connected && this._belief && this._belief.run === this.run) {
      belief = {
        ...this._belief.data,
        ageMs: Math.max(0, Math.round(Date.now() - this._belief.receivedAtWallMs)),
      };
    }

    return {
      t: Math.trunc(this.now),
      run: this.run,
      pose: {
        x: this.physics.pose.x,
        y: this.physics.pose.y,
        theta: this.physics.pose.theta,
      },
      v: this.physics.v,
      w: this.physics.w,
      collided: this.physics.collided,
      nearestM: this.physics.nearest(),
      world: {
        width: this._world.width,
        depth: this._world.depth,
        room: this._world.room,
        goal: { ...this._world.goal },
        start: { ...this._world.start },
        ...(this._world.tour && { tour: this._world.tour.map((stop) => ({ ...stop })) }),
        obstacles: this._world.obstacles.map((o) => ({ ...o })),
      },
      range: {
        us: this.physics.ultrasonic(),
        tof: this.physics.tof(),
      },
      fw: this.firmware.state,
      link: { ...this._link },
      faults: { ...this._faults },
      conditions: { ...this._conditions },
      cam: this._conditions.shake ? shakeAt(Math.trunc(this.now), this.physics.v, this.physics.w, this._shakeStrength) : STILL,
      shakeStrength: this._shakeStrength,
      mount: { ...this._mount },
      personWalking: Boolean(this._person?.walking),
      commands: this._commands.map((c) => ({ ...c })),
      addresses: [...this.addresses],
      tcpPort: this.tcpPort,
      app: {
        connected: this._app.connected,
        remote: this._app.remote,
        fps: stats ? stats.fps : 0,
        pageFps: stats ? stats.pageFps : 0,
        belief,
      },
    };
  }
}
