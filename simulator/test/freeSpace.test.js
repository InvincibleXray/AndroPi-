import test from 'node:test';
import assert from 'node:assert/strict';
import { freeSpace, ROBOT } from '../src/physics.js';

// Max spacing between adjacent sample points on any edge; error bounds follow directly from this:
// - cylinder: nearest rover sample is within STEP / 2 of the true closest point
// - box: each outline's nearest sample is within STEP / 2, so the pair is within STEP
const STEP = 0.004;
const CYL_TOL = STEP / 2 + 1e-12;
const BOX_TOL = STEP + 1e-12;

function sampleRect(cx, cy, hx, hy, theta) {
  const c = Math.cos(theta);
  const s = Math.sin(theta);
  const corners = [
    [cx + hx * c - hy * s, cy + hx * s + hy * c],
    [cx - hx * c - hy * s, cy - hx * s + hy * c],
    [cx - hx * c + hy * s, cy - hx * s - hy * c],
    [cx + hx * c + hy * s, cy + hx * s - hy * c],
  ];
  const pts = [];
  for (let e = 0; e < 4; e++) {
    const [x0, y0] = corners[e];
    const [x1, y1] = corners[(e + 1) % 4];
    const n = Math.max(1, Math.ceil(Math.hypot(x1 - x0, y1 - y0) / STEP));
    for (let k = 0; k < n; k++) {
      const t = k / n;
      pts.push(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t);
    }
  }
  return pts;
}

function bruteDistance(pose, o) {
  const c = Math.cos(pose.theta);
  const s = Math.sin(pose.theta);
  const hl = ROBOT.length / 2;
  const hw = ROBOT.width / 2;
  const roverPts = sampleRect(pose.x, pose.y, hl, hw, pose.theta);
  const inRover = (x, y) => {
    const dx = x - pose.x;
    const dy = y - pose.y;
    return Math.abs(dx * c + dy * s) <= hl && Math.abs(-dx * s + dy * c) <= hw;
  };

  if (o.kind === 'cylinder') {
    if (inRover(o.x, o.y)) return 0;
    let best = Infinity;
    for (let i = 0; i < roverPts.length; i += 2) {
      const d = Math.hypot(roverPts[i] - o.x, roverPts[i + 1] - o.y);
      if (d <= o.r) return 0;
      if (d < best) best = d;
    }
    return best - o.r;
  }

  const boxPts = sampleRect(o.x, o.y, o.w / 2, o.d / 2, 0);
  const hx = o.w / 2;
  const hy = o.d / 2;
  for (let i = 0; i < roverPts.length; i += 2) {
    if (Math.abs(roverPts[i] - o.x) <= hx && Math.abs(roverPts[i + 1] - o.y) <= hy) return 0;
  }
  for (let j = 0; j < boxPts.length; j += 2) {
    if (inRover(boxPts[j], boxPts[j + 1])) return 0;
  }
  let best2 = Infinity;
  for (let i = 0; i < roverPts.length; i += 2) {
    const rx = roverPts[i];
    const ry = roverPts[i + 1];
    for (let j = 0; j < boxPts.length; j += 2) {
      const dx = rx - boxPts[j];
      const dy = ry - boxPts[j + 1];
      const d2 = dx * dx + dy * dy;
      if (d2 < best2) best2 = d2;
    }
  }
  return Math.sqrt(best2);
}

function check(pose, o, label) {
  const got = freeSpace(pose, o);
  const ref = bruteDistance(pose, o);
  const tol = o.kind === 'cylinder' ? CYL_TOL : BOX_TOL;
  assert.ok(
    got >= -1e-12 && ref >= got - 1e-12 && ref <= got + tol,
    `${label}: got ${got} vs ref ${ref} (tol ${tol}) pose=${JSON.stringify(pose)} o=${JSON.stringify(o)}`,
  );
}

test('freeSpace matches brute-force outline sampling for random cylinders', () => {
  let seed = 42;
  const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
  const between = (lo, hi) => lo + (hi - lo) * rnd();

  for (let i = 0; i < 200; i++) {
    const pose = { x: between(-2, 2), y: between(-2, 2), theta: between(-10, 10) };
    const r = between(0.005, 0.4);
    const ang = between(0, Math.PI * 2);
    const regime = i % 3;
    const dist =
      regime === 0
        ? between(0, 0.2)
        : regime === 1
          ? r + (ROBOT.length + ROBOT.width) / 4 + between(-0.04, 0.04)
          : r + ROBOT.radius + between(0.1, 1.5);
    const o = { kind: 'cylinder', x: pose.x + dist * Math.cos(ang), y: pose.y + dist * Math.sin(ang), r };
    check(pose, o, `cylinder #${i}`);
  }
});

test('freeSpace matches brute-force outline sampling for random boxes', () => {
  let seed = 1337;
  const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
  const between = (lo, hi) => lo + (hi - lo) * rnd();

  for (let i = 0; i < 200; i++) {
    const pose = { x: between(-2, 2), y: between(-2, 2), theta: between(-10, 10) };
    const w = between(0.01, 0.6);
    const d = between(0.01, 0.6);
    const ang = between(0, Math.PI * 2);
    const boxHalf = (Math.abs(Math.cos(ang)) * w + Math.abs(Math.sin(ang)) * d) / 2;
    const regime = i % 3;
    const dist =
      regime === 0
        ? between(0, 0.15)
        : regime === 1
          ? boxHalf + (ROBOT.length + ROBOT.width) / 4 + between(-0.04, 0.04)
          : boxHalf + ROBOT.radius + between(0.1, 1.5);
    const o = { kind: 'box', x: pose.x + dist * Math.cos(ang), y: pose.y + dist * Math.sin(ang), w, d };
    check(pose, o, `box #${i}`);
  }
});

test('freeSpace matches brute-force for containment, touching, and thin obstacles', () => {
  const origin = { x: 1, y: 2, theta: 0 };
  const cornerAngle = Math.atan2(ROBOT.length, ROBOT.width);
  const cases = [
    ['rover inside box', origin, { kind: 'box', x: 1, y: 2, w: 3, d: 3 }],
    ['box inside rover', origin, { kind: 'box', x: 1, y: 2, w: 0.05, d: 0.05 }],
    ['rover inside cylinder', origin, { kind: 'cylinder', x: 1, y: 2, r: 1 }],
    ['cylinder inside rover', origin, { kind: 'cylinder', x: 1, y: 2, r: 0.02 }],
    ['face-touching box', origin, { kind: 'box', x: 1 + ROBOT.length / 2 + 0.1, y: 2, w: 0.2, d: 0.2 }],
    ['nearly touching box', origin, { kind: 'box', x: 1 + ROBOT.length / 2 + 0.1 + 1e-4, y: 2, w: 0.2, d: 0.2 }],
    ['corner-to-face touching', { x: 1, y: 2, theta: cornerAngle }, { kind: 'box', x: 1, y: 2 + ROBOT.radius + 0.1, w: 0.5, d: 0.2 }],
    ['corner-to-corner box', { x: 1, y: 2, theta: Math.PI / 4 }, { kind: 'box', x: 1.5, y: 2.5, w: 0.2, d: 0.2 }],
    ['cylinder touching corner', { x: 1, y: 2, theta: cornerAngle }, { kind: 'cylinder', x: 1, y: 2 + ROBOT.radius + 0.05, r: 0.05 }],
    ['thin box across rover', { x: 1, y: 2, theta: 0.4 }, { kind: 'box', x: 1, y: 2, w: 0.002, d: 1 }],
    ['thin box near corner tip', { x: 1, y: 2, theta: cornerAngle }, { kind: 'box', x: 1, y: 2 + ROBOT.radius - 0.0005, w: 1, d: 0.0006 }],
  ];
  for (const [label, pose, o] of cases) check(pose, o, label);
});
