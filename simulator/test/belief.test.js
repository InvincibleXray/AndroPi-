import test from 'node:test';
import assert from 'node:assert/strict';
import {
  MAX_CELLS,
  MAX_PATH_POINTS,
  MAX_STRING_LEN,
  appPointToWorld,
  appPoseToWorld,
  buildBelief,
  normalizeAngle,
  parseBelief,
  poseError,
  scoreMap,
} from '../src/belief.js';
import { Simulator } from '../src/simulator.js';
import { createWorld } from '../src/world.js';

const baseBelief = (overrides = {}) => ({
  type: 'belief',
  run: 1,
  t_ms: 100,
  origin_t_ms: 0,
  x: 0.5,
  y: 0.1,
  yaw_deg: 10,
  tracking: 'TRACKING',
  nav: 'NAVIGATING',
  reason: 'Path clear',
  goal: [1.0, 0.0],
  path: [[0.1, 0.0], [0.5, 0.1]],
  cell_m: 0.25,
  occ: [[1.0, 0.25]],
  free: [[0.5, 0.0]],
  ...overrides,
});

const approx = (actual, expected, eps = 1e-9, msg) => {
  assert.ok(Math.abs(actual - expected) <= eps, msg ?? `expected ${actual} ~= ${expected}`);
};

test('anchor transform rotates points and pose into world frame', () => {
  const anchor = { x: 2.0, y: 1.5, theta: Math.PI / 2 };

  const fwd = appPointToWorld(anchor, { x: 1.0, y: 0.0 });
  approx(fwd.x, 2.0);
  approx(fwd.y, 2.5);

  const left = appPointToWorld(anchor, { x: 0.0, y: 0.5 });
  approx(left.x, 1.5);
  approx(left.y, 1.5);

  const pose = appPoseToWorld(anchor, { x: 1.0, y: 0.5, yawDeg: 90 });
  approx(pose.x, 1.5);
  approx(pose.y, 2.5);
  approx(pose.theta, Math.PI);

  const parsed = parseBelief(
    JSON.stringify(
      baseBelief({
        x: 1.0,
        y: 0.5,
        yaw_deg: 45,
        goal: [0.0, 1.0],
        path: [[1.0, 0.0]],
        occ: [[0.0, -1.0]],
        free: [[0.5, 0.0]],
      }),
    ),
  );
  const world = createWorld();
  const built = buildBelief(parsed, anchor, { x: 1.5, y: 2.5, theta: (3 * Math.PI) / 4 }, 1.2, world, 15);
  approx(built.yaw0, Math.PI / 2);
  approx(built.pose.x, 1.5);
  approx(built.pose.y, 2.5);
  approx(built.pose.theta, (3 * Math.PI) / 4);
  approx(built.goal.x, 1.0);
  approx(built.goal.y, 1.5);
  approx(built.path[0].x, 2.0);
  approx(built.path[0].y, 2.5);
  approx(built.occ[0].x, 3.0);
  approx(built.occ[0].y, 1.5);
  approx(built.free[0].x, 2.0);
  approx(built.free[0].y, 2.0);
  approx(built.error.distM, 0);
  approx(built.error.yawDeg, 0);
  assert.equal(built.travelledM, 1.2);
  assert.equal(built.ageMs, 15);
});

test('error yaw wraps cleanly around +-180 degrees', () => {
  const deg = Math.PI / 180;
  const e1 = poseError({ x: 0, y: 0, theta: 179 * deg }, { x: 0, y: 0, theta: -179 * deg });
  approx(e1.yawDeg, 2, 1e-6);

  const e2 = poseError({ x: 0, y: 0, theta: -179 * deg }, { x: 0, y: 0, theta: 179 * deg });
  approx(e2.yawDeg, 2, 1e-6);

  const e3 = poseError({ x: 0, y: 0, theta: 0 }, { x: 0, y: 0, theta: Math.PI });
  approx(e3.yawDeg, 180, 1e-6);

  const e4 = poseError({ x: 0, y: 0, theta: 0 }, { x: 0, y: 0, theta: -Math.PI });
  approx(e4.yawDeg, 180, 1e-6);

  const e5 = poseError({ x: 3, y: 4, theta: 3 * Math.PI }, { x: 0, y: 0, theta: -Math.PI });
  approx(e5.distM, 5);
  approx(e5.yawDeg, 0, 1e-6);
  assert.ok(normalizeAngle(-Math.PI) === Math.PI);
});

test('map score counts correct occ cells and wrong free cells', () => {
  const world = createWorld();
  const cellM = 0.25;

  // box-1: x=1.1, y=0.65, w=0.45, d=0.4 -> x in [0.875, 1.325], y in [0.45, 0.85]
  // pillar: cylinder x=3.1, y=3.2, r=0.16
  const occ = [
    { x: 1.5, y: 0.65 }, // 0.175 m from box-1 surface -> correct
    { x: 1.575, y: 0.65 }, // exactly 0.25 m from box-1 surface -> correct
    { x: 3.1, y: 3.2 }, // inside pillar -> correct
    { x: 3.4, y: 3.2 }, // 0.14 m from pillar surface -> correct
    { x: 0.2, y: 2.0 }, // 0.2 m from outside west edge -> correct
    { x: -0.2, y: 2.0 }, // outside room -> correct
    { x: 2.5, y: 2.0 }, // open centre of room -> incorrect
  ];
  const free = [
    { x: 2.5, y: 2.0 }, // open room -> ok
    { x: 1.1, y: 0.65 }, // inside box-1 -> wrong
    { x: 3.1, y: 3.2 }, // inside pillar -> wrong
    { x: 5.2, y: 2.0 }, // outside room -> wrong
  ];

  const score = scoreMap(occ, free, cellM, world);
  assert.deepEqual(score, { occ: 7, occCorrect: 6, free: 4, freeWrong: 3 });
});

test('parseBelief validates structure, finite numbers, caps, and truncates strings', () => {
  assert.equal(parseBelief('not json'), null);
  assert.equal(parseBelief(JSON.stringify(baseBelief({ type: 'other' }))), null);
  assert.equal(parseBelief(JSON.stringify(baseBelief({ run: 0 }))), null);
  assert.equal(parseBelief(JSON.stringify(baseBelief({ run: 1.5 }))), null);
  assert.equal(parseBelief(JSON.stringify(baseBelief({ t_ms: -1 }))), null);
  assert.equal(parseBelief(JSON.stringify(baseBelief({ origin_t_ms: 1.2 }))), null);
  assert.equal(parseBelief(JSON.stringify(baseBelief({ x: 'bad' }))), null);
  assert.equal(parseBelief(JSON.stringify(baseBelief({ goal: [1] }))), null);
  assert.equal(parseBelief(JSON.stringify(baseBelief({ cell_m: 0 }))), null);
  assert.equal(parseBelief(JSON.stringify(baseBelief({ cell_m: -0.25 }))), null);
  assert.equal(parseBelief(JSON.stringify(baseBelief({ occ: [[1, 2, 3]] }))), null);
  assert.equal(parseBelief(JSON.stringify(baseBelief({ tracking: 42 }))), null);

  // JSON parses 1e309 as Infinity, which must be rejected.
  const infLine = JSON.stringify(baseBelief()).replace('"x":0.5', '"x":1e309');
  assert.equal(parseBelief(infLine), null);

  const tooManyCells = Array.from({ length: MAX_CELLS + 1 }, () => [0, 0]);
  assert.equal(parseBelief(JSON.stringify(baseBelief({ occ: tooManyCells }))), null);
  assert.equal(parseBelief(JSON.stringify(baseBelief({ free: tooManyCells }))), null);

  const tooManyPath = Array.from({ length: MAX_PATH_POINTS + 1 }, () => [0, 0]);
  assert.equal(parseBelief(JSON.stringify(baseBelief({ path: tooManyPath }))), null);

  const maxCells = Array.from({ length: MAX_CELLS }, () => [0.5, 0.5]);
  const maxPath = Array.from({ length: MAX_PATH_POINTS }, () => [0.1, 0.2]);
  const longStr = 'x'.repeat(MAX_STRING_LEN + 50);
  const ok = parseBelief(
    JSON.stringify(
      baseBelief({
        occ: maxCells,
        free: maxCells,
        path: maxPath,
        goal: null,
        tracking: longStr,
        nav: longStr,
        reason: longStr,
      }),
    ),
  );
  assert.ok(ok);
  assert.equal(ok.goal, null);
  assert.equal(ok.occ.length, MAX_CELLS);
  assert.equal(ok.free.length, MAX_CELLS);
  assert.equal(ok.path.length, MAX_PATH_POINTS);
  assert.equal(ok.tracking.length, MAX_STRING_LEN);
  assert.equal(ok.nav.length, MAX_STRING_LEN);
  assert.equal(ok.reason.length, MAX_STRING_LEN);
});

test('simulator ignores unknown origin and stale run beliefs, clears belief on reset', () => {
  const sim = new Simulator();
  sim.cameraConnect('test-cam');
  sim.step(200);

  // Unknown future origin ignored.
  assert.equal(sim.receiveBelief(JSON.stringify(baseBelief({ run: 1, t_ms: 200, origin_t_ms: 5000 }))), false);
  assert.equal(sim.snapshot().app.belief, null);

  // Valid belief accepted.
  assert.equal(sim.receiveBelief(JSON.stringify(baseBelief({ run: 1, t_ms: 200, origin_t_ms: 0 }))), true);
  assert.ok(sim.snapshot().app.belief);

  // Reset bumps run and clears belief; old run belief is ignored.
  sim.reset();
  assert.equal(sim.snapshot().run, 2);
  assert.equal(sim.snapshot().app.belief, null);
  assert.equal(sim.receiveBelief(JSON.stringify(baseBelief({ run: 1, t_ms: 200, origin_t_ms: 0 }))), false);
  assert.equal(sim.snapshot().app.belief, null);

  // Pre-reset origin is unknown in the new run.
  assert.equal(sim.receiveBelief(JSON.stringify(baseBelief({ run: 2, t_ms: 200, origin_t_ms: 0 }))), false);

  // Disconnecting clears belief even for current run.
  assert.equal(sim.receiveBelief(JSON.stringify(baseBelief({ run: 2, t_ms: 200, origin_t_ms: 200 }))), true);
  assert.ok(sim.snapshot().app.belief);
  sim.cameraDisconnect();
  assert.equal(sim.snapshot().app.belief, null);
});

test('simulator fwdAccel reflects acceleration over the preceding ~50 ms', () => {
  const sim = new Simulator();
  sim.connect('test');
  assert.equal(sim.fwdAccel(), 0);
  sim.receive('{"command":"DRIVE","v":0.6,"w":0,"ttl_ms":500}\n');
  sim.step(100);
  assert.ok(sim.fwdAccel() > 0, `expected positive accel, got ${sim.fwdAccel()}`);
});
