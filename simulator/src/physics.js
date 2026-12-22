export const ROBOT = Object.freeze({
  radius: 0.14,
  length: 0.22,
  width: 0.16,
  trackWidth: 0.20,
  sensorOffset: 0.11,
  maxSpeed: 1.0,
  motorTau: 0.08,
  ticksPerMetre: 1600,
  usMaxM: 4.0,
  tofMaxM: 2.0,
  minRangeM: 0.02,
});

/** Duty 0..255 to wheel speed in m/s, straight through zero: what the clean simulator drives. */
const IDEAL_MOTOR = Object.freeze({ speed: (duty) => (duty / 255) * ROBOT.maxSpeed, tau: ROBOT.motorTau });

/**
 * A yellow BO ("TT") gear motor 1:48 with a 65 mm wheel at 6 V: 200 rpm without load, +/-10 % from
 * one motor to the next (vendor data), so 0.68 m/s. The rest is an estimate, not measured: 10 % lost
 * under the weight of the rover, and friction it only overcomes from START_DUTY on; once it turns it
 * keeps turning down to KEEP_DUTY.
 */
export const BO_MOTOR = Object.freeze({
  topSpeed: 0.68 * 0.9,
  gainL: 1.05,
  gainR: 0.95,
  startDuty: 70,
  keepDuty: 50,
  zeroDuty: 35,
  tau: 0.12,
});

function boSpeed(duty, turning, gain) {
  const d = Math.abs(duty);
  if (d < (turning ? BO_MOTOR.keepDuty : BO_MOTOR.startDuty)) return 0;
  return Math.sign(duty) * gain * BO_MOTOR.topSpeed * (d - BO_MOTOR.zeroDuty) / (255 - BO_MOTOR.zeroDuty);
}

const MAX_SUBSTEP_S = 0.005;
const STOP_SNAP_MPS = 0.005;
const US_HALF_CONE_RAD = (12 * Math.PI) / 180;
const US_RAYS = 49;

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

export function hitsObstacle(x, y, r, o) {
  if (o.kind === 'cylinder') {
    const dx = x - o.x;
    const dy = y - o.y;
    const minD = r + o.r;
    return dx * dx + dy * dy < minD * minD;
  }
  const cx = clamp(x, o.x - o.w / 2, o.x + o.w / 2);
  const cy = clamp(y, o.y - o.d / 2, o.y + o.d / 2);
  const dx = x - cx;
  const dy = y - cy;
  return dx * dx + dy * dy < r * r;
}

function rayCylinder(ox, oy, dx, dy, o, maxT) {
  const fx = ox - o.x;
  const fy = oy - o.y;
  const c = fx * fx + fy * fy - o.r * o.r;
  if (c <= 0) return 0;
  const b = fx * dx + fy * dy;
  const disc = b * b - c;
  if (disc < 0) return Infinity;
  const t = -b - Math.sqrt(disc);
  return t >= 0 && t <= maxT ? t : Infinity;
}

function rayBox(ox, oy, dx, dy, o, maxT) {
  const minX = o.x - o.w / 2;
  const maxX = o.x + o.w / 2;
  const minY = o.y - o.d / 2;
  const maxY = o.y + o.d / 2;
  let tMin = 0;
  let tMax = maxT;

  if (Math.abs(dx) < 1e-12) {
    if (ox < minX || ox > maxX) return Infinity;
  } else {
    let t1 = (minX - ox) / dx;
    let t2 = (maxX - ox) / dx;
    if (t1 > t2) [t1, t2] = [t2, t1];
    tMin = Math.max(tMin, t1);
    tMax = Math.min(tMax, t2);
    if (tMin > tMax) return Infinity;
  }

  if (Math.abs(dy) < 1e-12) {
    if (oy < minY || oy > maxY) return Infinity;
  } else {
    let t1 = (minY - oy) / dy;
    let t2 = (maxY - oy) / dy;
    if (t1 > t2) [t1, t2] = [t2, t1];
    tMin = Math.max(tMin, t1);
    tMax = Math.min(tMax, t2);
    if (tMin > tMax) return Infinity;
  }

  return tMin >= 0 && tMin <= maxT ? tMin : Infinity;
}

function toTicks(floatTicks) {
  const t = Math.round(floatTicks);
  return t === 0 ? 0 : t;
}

export class RoverPhysics {
  constructor(world) {
    this.world = world;
    /** true: two BO gear motors in place of ideal ones. */
    this.boMotors = false;
    this._ticksL = 0;
    this._ticksR = 0;
    this.encL = 0;
    this.encR = 0;
    this.reset();
  }

  reset() {
    this.pose = {
      x: this.world.start.x,
      y: this.world.start.y,
      theta: this.world.start.theta,
    };
    this._vL = 0;
    this._vR = 0;
    this.v = 0;
    this.w = 0;
    this.collided = false;
    // Encoder counts are kept: a jump would look like electrical noise to the firmware.
  }

  step(dtS, dutyL, dutyR) {
    if (!(dtS > 0) || !Number.isFinite(dtS)) return;
    const dL = clamp(dutyL, -255, 255);
    const dR = clamp(dutyR, -255, 255);
    const steps = Math.ceil(dtS / MAX_SUBSTEP_S);
    const h = dtS / steps;
    const alpha = 1 - Math.exp(-h / (this.boMotors ? BO_MOTOR.tau : IDEAL_MOTOR.tau));
    let anyBlocked = false;

    for (let i = 0; i < steps; i++) {
      const targetL = this.boMotors ? boSpeed(dL, this._vL * dL > 0, BO_MOTOR.gainL) : IDEAL_MOTOR.speed(dL);
      const targetR = this.boMotors ? boSpeed(dR, this._vR * dR > 0, BO_MOTOR.gainR) : IDEAL_MOTOR.speed(dR);
      this._vL += (targetL - this._vL) * alpha;
      this._vR += (targetR - this._vR) * alpha;
      if (targetL === 0 && Math.abs(this._vL) < STOP_SNAP_MPS) this._vL = 0;
      if (targetR === 0 && Math.abs(this._vR) < STOP_SNAP_MPS) this._vR = 0;

      const v = (this._vL + this._vR) / 2;
      const w = (this._vR - this._vL) / ROBOT.trackWidth;
      const thetaMid = this.pose.theta + 0.5 * w * h;
      const dx = v * Math.cos(thetaMid) * h;
      const dy = v * Math.sin(thetaMid) * h;

      if (this._tryMove(this.pose.x + dx, this.pose.y + dy)) {
        this.pose.x += dx;
        this.pose.y += dy;
      } else {
        anyBlocked = true;
        if (dx !== 0 && this._tryMove(this.pose.x + dx, this.pose.y)) {
          this.pose.x += dx;
        } else if (dy !== 0 && this._tryMove(this.pose.x, this.pose.y + dy)) {
          this.pose.y += dy;
        }
      }

      this.pose.theta += w * h;
      this._ticksL += this._vL * h * ROBOT.ticksPerMetre;
      this._ticksR += this._vR * h * ROBOT.ticksPerMetre;
      this.v = v;
      this.w = w;
    }

    this.collided = anyBlocked;
    this.encL = toTicks(this._ticksL);
    this.encR = toTicks(this._ticksR);
  }

  _tryMove(x, y) {
    const r = ROBOT.radius;
    if (x - r < 0 || x + r > this.world.width || y - r < 0 || y + r > this.world.depth) {
      return false;
    }
    for (const o of this.world.obstacles) {
      if (hitsObstacle(x, y, r, o)) return false;
    }
    return true;
  }

  _sensorOrigin() {
    return {
      x: this.pose.x + ROBOT.sensorOffset * Math.cos(this.pose.theta),
      y: this.pose.y + ROBOT.sensorOffset * Math.sin(this.pose.theta),
    };
  }

  _castCone(halfAngleRad, rayCount, maxRange) {
    const { x: ox, y: oy } = this._sensorOrigin();
    let best = Infinity;
    for (let i = 0; i < rayCount; i++) {
      const offset = rayCount === 1 ? 0 : -halfAngleRad + (2 * halfAngleRad * i) / (rayCount - 1);
      const angle = this.pose.theta + offset;
      const dx = Math.cos(angle);
      const dy = Math.sin(angle);
      for (const o of this.world.obstacles) {
        const d =
          o.kind === 'cylinder'
            ? rayCylinder(ox, oy, dx, dy, o, maxRange)
            : rayBox(ox, oy, dx, dy, o, maxRange);
        if (d < best) best = d;
      }
    }
    return best <= maxRange ? Math.max(ROBOT.minRangeM, best) : null;
  }

  ultrasonic() {
    return this._castCone(US_HALF_CONE_RAD, US_RAYS, ROBOT.usMaxM);
  }

  tof() {
    return this._castCone(0, 1, ROBOT.tofMaxM);
  }
}
