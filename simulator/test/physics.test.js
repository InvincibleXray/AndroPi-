import test from 'node:test';
import assert from 'node:assert/strict';
import { createWorld } from '../src/world.js';
import { freeSpace, RoverPhysics, ROBOT } from '../src/physics.js';

const empty = (obstacles = [], start = { x: 1, y: 2, theta: 0 }) => ({ width: 5, depth: 4, start, obstacles });
const run = (p, s, l, r) => { for (let i = 0; i < Math.round(s / 0.005); i++) p.step(0.005, l, r); };
const near = (a, b, e, m) => assert.ok(Math.abs(a - b) <= e, `${m ?? ''} ${a} vs ${b}`);
const box = (x, y, w = 0.3, d = 0.3) => ({ id: 'b', kind: 'box', label: 'box', x, y, w, d, h: 0.3 });

test('equal duty drives straight at duty/255 m/s', () => {
  const p = new RoverPhysics(empty());
  run(p, 2, 128, 128);
  near(p.v, 128 / 255, 0.005);
  near(p.pose.x, 1 + (128 / 255) * (2 - 0.08), 0.02);
  near(p.pose.y, 2, 1e-6);
});
test('right wheel faster turns left; pivot stays in place', () => {
  const p = new RoverPhysics(empty());
  run(p, 1, -100, 100);
  assert.ok(p.pose.theta > 0);
  near(p.w, (2 * 100 / 255) / 0.2, 0.05);
  near(Math.hypot(p.pose.x - 1, p.pose.y - 2), 0, 0.002);
});
test('zero duty comes to a complete stop', () => {
  const p = new RoverPhysics(empty());
  run(p, 1, 255, 255);
  run(p, 1, 0, 0);
  assert.equal(p.v, 0);
  assert.equal(p.w, 0);
});
test('encoders count signed integer ticks', () => {
  const p = new RoverPhysics(empty());
  run(p, 1, 128, -128);
  assert.ok(Number.isInteger(p.encL) && Number.isInteger(p.encR));
  near(p.encL, 1600 * (128 / 255) * 0.92, 25);
  near(p.encR, -p.encL, 1);
});
test('a box stops the rover, which can reverse away', () => {
  const b = box(2, 2);
  const p = new RoverPhysics(empty([b]));
  run(p, 4, 255, 255);
  assert.equal(p.collided, true);
  assert.ok(freeSpace(p.pose, b) > 0);
  assert.ok(p.pose.x < 2);
  const x = p.pose.x;
  run(p, 1, -128, -128);
  assert.ok(p.pose.x < x - 0.2);
  assert.equal(p.collided, false);
});
test('no tunnelling with a large time step', () => {
  const p = new RoverPhysics(empty([box(2, 2, 0.02, 2)]));
  for (let i = 0; i < 20; i++) p.step(0.25, 255, 255);
  assert.ok(p.pose.x < 2);
});
test('random driving never enters an obstacle or leaves the room', () => {
  const w = createWorld();
  const p = new RoverPhysics(w);
  let seed = 7;
  const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
  for (let i = 0; i < 1500; i++) {
    run(p, 0.2, Math.round(rnd() * 510 - 200), Math.round(rnd() * 510 - 200));
    assert.ok(p.pose.x > 0 && p.pose.x < 5 && p.pose.y > 0 && p.pose.y < 4);
    for (const o of w.obstacles) assert.ok(freeSpace(p.pose, o) > 0, `${o.id} at step ${i}`);
  }
});
test('ranges are measured from the sensor and rotate with the rover', () => {
  const p = new RoverPhysics(empty([box(2.5, 2, 0.2, 1)]));
  near(p.tof(), 2.4 - 1.11, 1e-6);
  near(p.ultrasonic(), 2.4 - 1.11, 1e-6);
  const q = new RoverPhysics(empty([box(2.5, 2, 0.2, 1)], { x: 1, y: 2, theta: Math.PI }));
  assert.equal(q.tof(), null);
  assert.equal(q.ultrasonic(), null);
});
test('ultrasonic cone sees a thin leg that the ToF misses', () => {
  const p = new RoverPhysics(empty([{ id: 'l', kind: 'cylinder', label: 'leg', x: 2.11, y: 2.1, r: 0.02, h: 0.4 }]));
  assert.equal(p.tof(), null);
  near(p.ultrasonic(), Math.hypot(1, 0.1) - 0.02, 0.01);
});
test('range limits: ToF 2 m, ultrasonic 4 m', () => {
  const p = new RoverPhysics(empty([box(4.3, 2, 0.2, 1)]));
  assert.equal(p.tof(), null);
  near(p.ultrasonic(), 4.2 - 1.11, 1e-6);
});
test('world: walls, furniture and a clear start', () => {
  const w = createWorld();
  for (const id of ['wall-n', 'wall-s', 'wall-e', 'wall-w']) assert.ok(w.obstacles.some((o) => o.id === id), id);
  assert.equal(new Set(w.obstacles.map((o) => o.id)).size, w.obstacles.length);
  assert.notEqual(createWorld().obstacles, w.obstacles);
  const p = new RoverPhysics(w);
  assert.ok((p.ultrasonic() ?? 4) >= 1.2);
});
test('free space is measured from the outline of the rover', () => {
  const at = (theta) => ({ x: 1, y: 2, theta });
  near(freeSpace(at(0), box(2, 2, 0.4, 0.4)), 0.8 - ROBOT.length / 2, 1e-9);
  near(freeSpace(at(Math.PI / 2), box(2, 2, 0.4, 0.4)), 0.8 - ROBOT.width / 2, 1e-9);
  const pillar = { kind: 'cylinder', x: 1, y: 2.5, r: 0.1 };
  near(freeSpace(at(0), pillar), 0.4 - ROBOT.width / 2, 1e-9);
  near(freeSpace(at(Math.atan2(ROBOT.length, ROBOT.width)), pillar), 0.4 - ROBOT.radius, 1e-9);
  assert.equal(freeSpace(at(0), box(1.1, 2, 0.1, 0.1)), 0);
  assert.equal(freeSpace(at(0), box(1, 2, 3, 3)), 0, 'all inside it');
});
test('a corner bumps into what stands beside a rover that turns on the spot', () => {
  const beside = box(1, 2 + ROBOT.width / 2 + 0.02 + 0.2, 2, 0.4);
  const p = new RoverPhysics(empty([beside]));
  run(p, 2, -100, 100);
  assert.equal(p.collided, true);
  assert.ok(p.pose.theta < 1, 'it cannot turn on');
  assert.ok(p.nearest() > 0);
  const free = new RoverPhysics(empty([{ ...beside, y: 2 + ROBOT.radius + 0.01 + 0.2 }]));
  run(free, 2, -100, 100);
  assert.equal(free.collided, false);
});
