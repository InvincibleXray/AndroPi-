import test from 'node:test';
import assert from 'node:assert/strict';
import { CONDITION_IDS, shakeAt } from '../src/conditions.js';
import { Simulator } from '../src/simulator.js';
import { startServer } from '../src/server.js';

const person = (s) => s.snapshot().world.obstacles.find((o) => o.id === 'person');
const run = (s, seconds, each) => {
  for (let i = 0; i < seconds * 20; i++) {
    s.step(50);
    each?.();
  }
};

test('everything is off at the start, and the snapshot says so', () => {
  const snap = new Simulator().snapshot();
  assert.deepEqual(Object.keys(snap.conditions), [...CONDITION_IDS]);
  assert.ok(Object.values(snap.conditions).every((on) => on === false));
  assert.equal(snap.cam.pitchDeg, 0);
  assert.equal(person(new Simulator()), undefined);
});

test('conditions stay on over a reset; an unknown one is refused', () => {
  const s = new Simulator();
  for (const id of CONDITION_IDS) assert.equal(s.setCondition(id, true), true);
  s.reset();
  assert.ok(Object.values(s.snapshot().conditions).every((on) => on === true));
  assert.equal(s.snapshot().world.obstacles.filter((o) => o.id === 'person').length, 1);
  assert.equal(s.setCondition('rain', true), false);
  assert.equal(s.setCondition('toString', true), false);
  s.setCondition('person', false);
  assert.equal(person(s), undefined);
});

test('the phone rocks only while the rover moves, by about a degree at most', () => {
  let most = 0;
  for (let t = 0; t < 5000; t += 10) {
    assert.equal(Math.abs(shakeAt(t, 0, 0).pitchDeg), 0);
    most = Math.max(most, Math.abs(shakeAt(t, 0.3, 0).pitchDeg));
    assert.ok(Math.abs(shakeAt(t, 0.02, 0).pitchDeg) < 0.1);
  }
  assert.ok(most > 0.6 && most < 1.0, `${most}`);
  // The rate belongs to the angle: needed for the blur of one picture
  const a = shakeAt(1000, 0.3, 0);
  const b = shakeAt(1001, 0.3, 0);
  assert.ok(Math.abs((b.pitchDeg - a.pitchDeg) / 0.001 - a.pitchRateDps) < 2);
});

test('the person crosses the way ahead again and again, and the ultrasonic sees it', () => {
  const s = new Simulator();
  s.setCondition('person', true);
  const ys = [];
  let nearest = 4;
  run(s, 20, () => {
    ys.push(person(s).y);
    nearest = Math.min(nearest, s.snapshot().range.us ?? 4);
  });
  assert.ok(Math.min(...ys) < 1.45 && Math.max(...ys) > 2.5);
  assert.ok(ys.filter((y, i) => i && (y - 2) * (ys[i - 1] - 2) < 0).length >= 2, 'crosses more than once');
  assert.ok(nearest < 1.0, `${nearest}`);
});

test('the person stops in front of the rover, but the rover can still drive into them', () => {
  const s = new Simulator();
  s.setCondition('person', true);
  s.physics.pose = { x: 1.9, y: 2.0, theta: -Math.PI / 2 };
  run(s, 12, () => assert.ok(2.0 - person(s).y >= 0.5 && !s.snapshot().collided));
  for (let i = 0; i < 400; i++) s.physics.step(0.005, 120, 120);
  assert.equal(s.physics.collided, true);
});

test('the person turns back when the rover stays in the way', () => {
  const s = new Simulator();
  s.setCondition('person', true);
  s.physics.pose = { x: 1.9, y: 2.3, theta: -Math.PI / 2 };
  const ys = [];
  run(s, 12, () => ys.push(person(s).y));
  const turned = ys.findIndex((y, i) => i > 0 && y < ys[i - 1]);
  assert.ok(turned > 0 && Math.max(...ys) < 1.76, `${Math.max(...ys)}`);
});

test('the person never walks through a dropped box and is not put on top of one', () => {
  const s = new Simulator();
  s.physics.pose = { x: 1.2, y: 1.35, theta: 0 };
  assert.equal(s.dropBox(), true);
  assert.match(s.setCondition('person', true), /No room/);
  assert.equal(s.snapshot().conditions.person, false);
  s.clearBoxes();
  s.physics.pose = { x: 1.2, y: 2.1, theta: 0 };
  s.dropBox();
  assert.equal(s.setCondition('person', true), true);
  run(s, 10, () => assert.ok(person(s).y < 1.9));
});

test('over HTTP: a condition can be switched, bad requests are refused', async (t) => {
  const s = await startServer({ tcpPort: 0, tcpHost: '127.0.0.1', httpPort: 0, cameraPort: 0 });
  t.after(() => s.close());
  const post = (body) =>
    fetch(`http://127.0.0.1:${s.httpPort}/action`, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
  assert.equal((await post({ action: 'condition', id: 'shake', value: true })).status, 204);
  assert.equal((await post({ action: 'condition', id: 'shake' })).status, 400);
  assert.equal((await post({ action: 'condition', id: 'nope', value: true })).status, 400);
});
