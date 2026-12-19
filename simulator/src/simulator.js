import { FirmwareSim } from './firmware.js';
import { RoverPhysics, ROBOT } from './physics.js';
import { createWorld } from './world.js';

const TICK_MS = 5;
const DEFAULT_ENABLED_SENSORS = ['us_front', 'imu_ext'];
const DROPPED_BOX_SIZE = 0.25;
const DROPPED_BOX_HEIGHT = 0.3;
const DROPPED_BOX_OFFSET = ROBOT.sensorOffset + 0.6;
const MAX_COMMANDS = 8;
const MAX_COMMAND_CHARS = 255;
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
    this._world = createWorld();
    this.physics = new RoverPhysics(this._world);
    this.firmware = new FirmwareSim({ now: 0, enabledSensors });
    this._link = { connected: false, remote: null, blocked: false };
    this._faults = { us_front: false, tof_front: false, enc: false, imu_ext: false };
    this._commands = [];
    this._cmdBuffer = '';
    this._dropSeq = 0;
    this.addresses = [];
    this.tcpPort = null;
  }

  step(dtMs) {
    if (!(dtMs > 0) || !Number.isFinite(dtMs)) return [];
    this._accumMs += dtMs;
    const out = [];

    while (this._accumMs >= TICK_MS) {
      this._accumMs -= TICK_MS;
      this.now += TICK_MS;
      const fw = this.firmware.state;
      this.physics.step(TICK_MS / 1000, fw.dutyL, fw.dutyR);
      const lines = this.firmware.tick(this.now, this._readSensors());
      for (const line of lines) out.push(line);
    }

    return out;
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

  reset() {
    this._world = createWorld();
    this.physics.world = this._world;
    this.physics.reset();
    this.firmware.receive(STOP_CMD, this.now);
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
    return {
      t: Math.trunc(this.now),
      pose: {
        x: this.physics.pose.x,
        y: this.physics.pose.y,
        theta: this.physics.pose.theta,
      },
      v: this.physics.v,
      w: this.physics.w,
      collided: this.physics.collided,
      world: {
        width: this._world.width,
        depth: this._world.depth,
        start: { ...this._world.start },
        obstacles: this._world.obstacles.map((o) => ({ ...o })),
      },
      range: {
        us: this.physics.ultrasonic(),
        tof: this.physics.tof(),
      },
      fw: this.firmware.state,
      link: { ...this._link },
      faults: { ...this._faults },
      commands: this._commands.map((c) => ({ ...c })),
      addresses: [...this.addresses],
      tcpPort: this.tcpPort,
    };
  }
}
