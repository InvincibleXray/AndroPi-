/** Real-world trouble the clean simulator leaves out. Each one can be switched on by itself. */
export const CONDITION_IDS = Object.freeze(['blur', 'shake', 'plainFloor', 'dark', 'person', 'boMotors']);

const TAU = 2 * Math.PI;

/** Little, medium and strong shaking are all possible: allowed factors for `shakeAt`. */
export const SHAKE_LIMITS = Object.freeze([0.25, 3]);

/** [amplitude in degrees (metres for height), frequency in Hz, phase] at full shaking. */
const PITCH = [[0.55, 7.3, 0], [0.35, 11.9, 1.1]];
const ROLL = [[0.4, 6.1, 0.4], [0.25, 13.3, 2.0]];
const HEIGHT = [[0.0015, 9.7, 0.7]];

const sum = (waves, t) => waves.reduce((s, [a, f, p]) => s + a * Math.sin(TAU * f * t + p), 0);
const rate = (waves, t) => waves.reduce((s, [a, f, p]) => s + a * TAU * f * Math.cos(TAU * f * t + p), 0);

/**
 * How a phone on a small rover without springs rocks while it drives over tiles: not at all when it
 * stands, fully from 0.2 m/s or 1.5 rad/s on, times `strength`. How much a real one rocks is not known. Pitch is positive looking down, roll positive to the right.
 */
export function shakeAt(tMs, v, w, strength = 1) {
  const s = strength * Math.min(1, Math.abs(v) / 0.2 + Math.abs(w) / 1.5);
  const t = tMs / 1000;
  return {
    pitchDeg: s * sum(PITCH, t),
    rollDeg: s * sum(ROLL, t),
    upM: s * sum(HEIGHT, t),
    pitchRateDps: s * rate(PITCH, t),
    rollRateDps: s * rate(ROLL, t),
  };
}

export const STILL = Object.freeze({ pitchDeg: 0, rollDeg: 0, upM: 0, pitchRateDps: 0, rollRateDps: 0 });

const WALK = Object.freeze({ x: 1.9, fromY: 1.35, toY: 2.6, speed: 0.5, waitS: 1.5 });
/** A person sees the rover and stops in front of it: only the rover can cause a collision. */
const KEEP_AWAY_M = 0.4;
/** Nobody stands before a rover for ever: after this long the person turns back. */
const PATIENCE_S = 2;

/** Walks to and fro across the way ahead of the start, with a rest at each end. */
export class Person {
  constructor() {
    this.body = { id: 'person', kind: 'cylinder', label: 'Person', x: WALK.x, y: WALK.fromY, r: 0.16, h: 1.7 };
    this._dir = 1;
    this._wait = WALK.waitS;
    this._blocked = 0;
    this.walking = false;
  }

  step(dtS, rover, isFree) {
    this.walking = false;
    if (this._wait > 0) {
      this._wait -= dtS;
      return;
    }
    const b = this.body;
    const y = b.y + this._dir * WALK.speed * dtS;
    const now = Math.hypot(b.x - rover.x, b.y - rover.y);
    const next = Math.hypot(b.x - rover.x, y - rover.y);
    if (next < KEEP_AWAY_M + b.r && next < now) {
      this._blocked += dtS;
      if (this._blocked >= PATIENCE_S) {
        this._blocked = 0;
        this._dir = -this._dir;
      }
      return;
    }
    if ((this._dir > 0 && y >= WALK.toY) || (this._dir < 0 && y <= WALK.fromY) || !isFree(b.x, y, b.r)) {
      this._dir = -this._dir;
      this._wait = WALK.waitS;
      return;
    }
    b.y = y;
    this._blocked = 0;
    this.walking = true;
  }
}
