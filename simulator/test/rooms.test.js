import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { hitsObstacle, ROBOT, RoverPhysics } from '../src/physics.js';
import { Simulator } from '../src/simulator.js';
import { createWorld, ROOMS } from '../src/world.js';

/** Can a rover get from start to goal with this much free space around it? */
function reachable(world, spareM) {
  const cell = 0.05;
  const free = (i, j) => !world.obstacles.some((o) => hitsObstacle(i * cell, j * cell, ROBOT.radius + spareM, o));
  const at = ({ x, y }) => [Math.round(x / cell), Math.round(y / cell)];
  const [gi, gj] = at(world.goal);
  const todo = [at(world.start)];
  const seen = new Set();
  while (todo.length > 0) {
    const [i, j] = todo.pop();
    if (seen.has(`${i},${j}`) || i < 0 || j < 0 || i * cell > world.width || j * cell > world.depth || !free(i, j)) continue;
    if (i === gi && j === gj) return true;
    seen.add(`${i},${j}`);
    todo.push([i + 1, j], [i - 1, j], [i, j + 1], [i, j - 1]);
  }
  return false;
}

for (const room of Object.keys(ROOMS)) {
  test(`room ${room}: four walls, own ids, and the goal can be reached with 5 cm to spare`, () => {
    const w = createWorld(room);
    for (const id of ['wall-n', 'wall-s', 'wall-e', 'wall-w']) assert.ok(w.obstacles.some((o) => o.id === id), id);
    assert.equal(new Set(w.obstacles.map((o) => o.id)).size, w.obstacles.length);
    assert.ok((new RoverPhysics(w).ultrasonic() ?? 4) >= 0.5, 'room to set off');
    assert.ok(reachable(w, 0.05));
  });
}

test('the house: every stop of the tour can be reached from the one before', () => {
  const w = createWorld('house');
  let from = w.start;
  for (const goal of w.tour) {
    assert.ok(reachable({ ...w, start: from, goal }, 0.05), JSON.stringify(goal));
    from = goal;
  }
  assert.ok(Math.hypot(from.x - w.start.x, from.y - w.start.y) < 0.2, 'ends where it began');
});

test('the tour of the house is told to who listens, and only there', () => {
  const s = new Simulator();
  assert.equal(s.snapshot().world.tour, undefined);
  s.setRoom('house');
  assert.deepEqual(s.snapshot().world.tour, createWorld('house').tour);
});

test('the simulator changes the room, keeps it over a reset, and refuses an unknown one', () => {
  const s = new Simulator();
  assert.equal(s.snapshot().world.room, 'living');
  const run = s.snapshot().run;
  assert.equal(s.setRoom('door'), true);
  s.reset();
  assert.equal(s.snapshot().world.room, 'door');
  assert.ok(s.snapshot().run > run);
  assert.equal(s.setRoom('toString'), false);
});

test('the page offers every room', () => {
  const app = readFileSync(new URL('../public/app.js', import.meta.url), 'utf8');
  for (const [id, { label }] of Object.entries(ROOMS)) assert.ok(app.includes(`['${id}', '${label}']`), id);
});
