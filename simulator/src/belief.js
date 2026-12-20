export const MAX_CELLS = 600;
export const MAX_PATH_POINTS = 200;
export const MAX_STRING_LEN = 120;

const DEG_TO_RAD = Math.PI / 180;
const RAD_TO_DEG = 180 / Math.PI;
const SCORE_EPS = 1e-9;

function isFiniteNum(v) {
  return typeof v === 'number' && Number.isFinite(v);
}

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

function readString(v) {
  if (v === undefined || v === null) return '';
  if (typeof v !== 'string') return null;
  return v.slice(0, MAX_STRING_LEN);
}

function readPoint(v) {
  if (!Array.isArray(v) || v.length !== 2) return null;
  if (!isFiniteNum(v[0]) || !isFiniteNum(v[1])) return null;
  return { x: v[0], y: v[1] };
}

function readPointList(v, maxLen) {
  if (v === undefined) return [];
  if (!Array.isArray(v) || v.length > maxLen) return null;
  const out = new Array(v.length);
  for (let i = 0; i < v.length; i++) {
    const p = readPoint(v[i]);
    if (!p) return null;
    out[i] = p;
  }
  return out;
}

export function normalizeAngle(rad) {
  let a = (rad + Math.PI) % (2 * Math.PI);
  if (a < 0) a += 2 * Math.PI;
  a -= Math.PI;
  return a === -Math.PI ? Math.PI : a;
}

export function parseBelief(line) {
  if (typeof line !== 'string') return null;
  let obj;
  try {
    obj = JSON.parse(line);
  } catch {
    return null;
  }
  if (!obj || typeof obj !== 'object' || Array.isArray(obj)) return null;
  if (obj.type !== 'belief') return null;
  if (!Number.isInteger(obj.run) || obj.run < 1) return null;
  if (!Number.isInteger(obj.t_ms) || obj.t_ms < 0) return null;
  if (!Number.isInteger(obj.origin_t_ms) || obj.origin_t_ms < 0) return null;
  if (!isFiniteNum(obj.x) || !isFiniteNum(obj.y) || !isFiniteNum(obj.yaw_deg)) return null;

  const tracking = readString(obj.tracking);
  const nav = readString(obj.nav);
  const reason = readString(obj.reason);
  if (tracking === null || nav === null || reason === null) return null;

  let goal = null;
  if (obj.goal !== null && obj.goal !== undefined) {
    goal = readPoint(obj.goal);
    if (!goal) return null;
  }

  const path = readPointList(obj.path, MAX_PATH_POINTS);
  const occ = readPointList(obj.occ, MAX_CELLS);
  const free = readPointList(obj.free, MAX_CELLS);
  if (!path || !occ || !free) return null;

  let cellM = 0;
  if (obj.cell_m !== undefined) {
    if (!isFiniteNum(obj.cell_m) || obj.cell_m <= 0) return null;
    cellM = obj.cell_m;
  } else if (occ.length > 0 || free.length > 0) {
    return null;
  }

  return {
    run: obj.run,
    tMs: obj.t_ms,
    originTMs: obj.origin_t_ms,
    x: obj.x,
    y: obj.y,
    yawDeg: obj.yaw_deg,
    tracking,
    nav,
    reason,
    goal,
    path,
    cellM,
    occ,
    free,
  };
}

export function appPointToWorld(anchor, point) {
  const c = Math.cos(anchor.theta);
  const s = Math.sin(anchor.theta);
  return {
    x: anchor.x + point.x * c - point.y * s,
    y: anchor.y + point.x * s + point.y * c,
  };
}

export function appPoseToWorld(anchor, pose) {
  const p = appPointToWorld(anchor, pose);
  const yawRad = pose.yawRad !== undefined ? pose.yawRad : pose.yawDeg * DEG_TO_RAD;
  return {
    x: p.x,
    y: p.y,
    theta: normalizeAngle(anchor.theta + yawRad),
  };
}

export function poseError(beliefPose, truthPose) {
  return {
    distM: Math.hypot(beliefPose.x - truthPose.x, beliefPose.y - truthPose.y),
    yawDeg: Math.abs(normalizeAngle(beliefPose.theta - truthPose.theta)) * RAD_TO_DEG,
  };
}

export function pointInsideBlocked(x, y, world) {
  if (x < 0 || x > world.width || y < 0 || y > world.depth) return true;
  for (const o of world.obstacles) {
    if (o.kind === 'cylinder') {
      const dx = x - o.x;
      const dy = y - o.y;
      if (dx * dx + dy * dy < o.r * o.r) return true;
    } else {
      const hw = o.w / 2;
      const hd = o.d / 2;
      if (x > o.x - hw && x < o.x + hw && y > o.y - hd && y < o.y + hd) return true;
    }
  }
  return false;
}

export function distanceToBlocked(x, y, world) {
  if (x < 0 || x > world.width || y < 0 || y > world.depth) return 0;
  let best = Math.min(x, world.width - x, y, world.depth - y);
  for (const o of world.obstacles) {
    let d;
    if (o.kind === 'cylinder') {
      // Interior counts as distance 0 so occ cells inside large obstacles still score correct.
      d = Math.max(0, Math.hypot(x - o.x, y - o.y) - o.r);
    } else {
      const cx = clamp(x, o.x - o.w / 2, o.x + o.w / 2);
      const cy = clamp(y, o.y - o.d / 2, o.y + o.d / 2);
      d = Math.hypot(x - cx, y - cy);
    }
    if (d < best) best = d;
    if (best === 0) return 0;
  }
  return best;
}

export function scoreMap(occWorld, freeWorld, cellM, world) {
  let occCorrect = 0;
  for (const c of occWorld) {
    if (distanceToBlocked(c.x, c.y, world) <= cellM + SCORE_EPS) occCorrect++;
  }
  let freeWrong = 0;
  for (const c of freeWorld) {
    if (pointInsideBlocked(c.x, c.y, world)) freeWrong++;
  }
  return {
    occ: occWorld.length,
    occCorrect,
    free: freeWorld.length,
    freeWrong,
  };
}

export function buildBelief(parsed, anchor, truth, travelledM, world, ageMs) {
  const pose = appPoseToWorld(anchor, parsed);
  const goal = parsed.goal ? appPointToWorld(anchor, parsed.goal) : null;
  const path = parsed.path.map((p) => appPointToWorld(anchor, p));
  const occ = parsed.occ.map((p) => appPointToWorld(anchor, p));
  const free = parsed.free.map((p) => appPointToWorld(anchor, p));
  return {
    ageMs,
    pose,
    truth: { x: truth.x, y: truth.y, theta: truth.theta },
    error: poseError(pose, truth),
    travelledM,
    tracking: parsed.tracking,
    nav: parsed.nav,
    reason: parsed.reason,
    goal,
    path,
    cellM: parsed.cellM,
    occ,
    free,
    yaw0: anchor.theta,
    map: scoreMap(occ, free, parsed.cellM, world),
  };
}
