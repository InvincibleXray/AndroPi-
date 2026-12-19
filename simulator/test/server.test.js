import test from 'node:test';
import assert from 'node:assert/strict';
import net from 'node:net';
import http from 'node:http';
import { startServer } from '../src/server.js';
import { Simulator } from '../src/simulator.js';

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
async function until(fn, ms = 3000) {
  for (const end = Date.now() + ms; Date.now() < end; await sleep(10)) { const v = fn(); if (v) return v; }
  assert.fail('timeout: ' + fn);
}
async function phone(port) {
  const s = net.connect(port, '127.0.0.1');
  const p = { s, lines: [], closed: false };
  let buf = '';
  s.on('data', (d) => { buf += d; const a = buf.split('\n'); buf = a.pop(); p.lines.push(...a.map((x) => JSON.parse(x))); });
  s.on('close', () => { p.closed = true; });
  s.on('error', () => {});
  p.send = (o) => s.write(JSON.stringify(o) + '\n');
  p.telem = () => p.lines.filter((l) => 'uptime_ms' in l).at(-1);
  await new Promise((r) => s.once('connect', r));
  return p;
}
const request = (port, path, { method = 'GET', body, headers = {} } = {}) => new Promise((res, rej) => {
  const r = http.request({ port, host: '127.0.0.1', path, method, headers }, (m) => { let t = ''; m.on('data', (d) => (t += d)); m.on('end', () => res({ status: m.statusCode, text: t, type: m.headers['content-type'] })); });
  r.on('error', rej); r.end(body);
});
const action = (port, o, headers = { 'content-type': 'application/json' }) => request(port, '/action', { method: 'POST', body: JSON.stringify(o), headers });
const start = (t) => startServer({ tcpPort: 0, tcpHost: '127.0.0.1', httpPort: 0 }).then((s) => { t.after(() => s.close()); return s; });

test('core: reflex halts the rover before the wall, reset keeps the E-stop latch', () => {
  const sim = new Simulator();
  sim.connect('test');
  for (let i = 0; i < 100; i++) { sim.receive('{"command":"DRIVE","v":0.5,"w":0,"ttl_ms":500}\n'); sim.step(100); }
  assert.equal(sim.snapshot().collided, false);
  assert.ok(sim.snapshot().range.us < 0.16 && sim.snapshot().range.us > 0.02, String(sim.snapshot().range.us));
  assert.equal(sim.physics.v, 0);
  sim.receive('{"command":"ESTOP"}\n');
  sim.reset();
  assert.equal(sim.snapshot().fw.estopLatched, true);
  assert.equal(sim.snapshot().link.connected, true);
  assert.deepEqual(sim.snapshot().pose, sim.snapshot().world.start);
});
test('core: dropBox ahead, refused when occupied, cleared', () => {
  const sim = new Simulator();
  const n = sim.snapshot().world.obstacles.length;
  assert.equal(sim.dropBox(), true);
  assert.ok(sim.snapshot().range.us < 0.75);
  assert.equal(sim.dropBox(), false);
  sim.clearBoxes();
  assert.equal(sim.snapshot().world.obstacles.length, n);
});
test('core: same input gives the same result for any step size', () => {
  const go = (dt) => { const s = new Simulator(); s.connect('x'); s.receive('{"command":"DRIVE","v":0.4,"w":0.5,"ttl_ms":1000}\n'); for (let t = 0; t < 900; t += dt) s.step(dt); return s.snapshot().pose; };
  assert.deepEqual(go(3), go(100));
});
test('core: a faulted sensor disappears', () => {
  const sim = new Simulator();
  sim.step(300);
  sim.setFault('us_front', true);
  sim.step(1000);
  assert.equal(sim.snapshot().fw.sensors[0].status, 'ABSENT');
  assert.equal(sim.snapshot().faults.us_front, true);
});
test('phone: handshake, drive, E-STOP, all lines marked sim', async (t) => {
  const s = await start(t);
  const p = await phone(s.tcpPort);
  t.after(() => p.s.destroy());
  await until(() => p.telem() && p.lines.some((l) => l.type === 'CAPS'));
  const x0 = s.simulator.snapshot().pose.x, y0 = s.simulator.snapshot().pose.y;
  const timer = setInterval(() => p.send({ command: 'DRIVE', v: 0.5, w: 0, ttl_ms: 400, seq: 5 }), 100);
  await sleep(700);
  clearInterval(timer);
  const pose = s.simulator.snapshot().pose;
  assert.ok(Math.hypot(pose.x - x0, pose.y - y0) > 0.15);
  p.send({ command: 'EMERGENCY_STOP' });
  await until(() => p.telem().estop_latched && p.telem().pwm_l === 0);
  assert.ok(p.lines.every((l) => l.sim === true));
  assert.ok(s.simulator.snapshot().commands.length > 0 && s.simulator.snapshot().commands.length <= 8);
});
test('closing the phone stops the motors', async (t) => {
  const s = await start(t);
  const p = await phone(s.tcpPort);
  await until(() => p.telem());
  p.send({ command: 'MOVE_FORWARD', value: 0.5 });
  await until(() => s.simulator.snapshot().fw.dutyL > 0);
  p.s.destroy();
  await until(() => s.simulator.snapshot().fw.dutyL === 0, 500);
  assert.equal(s.simulator.snapshot().link.connected, false);
});
test('a new phone replaces the old one and stays connected', async (t) => {
  const s = await start(t);
  const a = await phone(s.tcpPort);
  await until(() => a.telem());
  const b = await phone(s.tcpPort);
  t.after(() => b.s.destroy());
  await until(() => a.closed && b.telem());
  const n = b.lines.length;
  await sleep(400);
  assert.ok(b.lines.length > n);
  assert.equal(s.simulator.snapshot().link.connected, true);
});
test('link block drops and refuses the phone, unblock lets it back', async (t) => {
  const s = await start(t);
  const a = await phone(s.tcpPort);
  await until(() => a.telem());
  assert.equal((await action(s.httpPort, { action: 'linkBlocked', value: true })).status, 204);
  await until(() => a.closed);
  const b = await phone(s.tcpPort);
  await until(() => b.closed);
  assert.equal(b.lines.length, 0);
  await action(s.httpPort, { action: 'linkBlocked', value: false });
  const c = await phone(s.tcpPort);
  t.after(() => c.s.destroy());
  await until(() => c.telem());
});
test('http: validation, host check, traversal', async (t) => {
  const s = await start(t);
  assert.equal((await action(s.httpPort, { action: 'nope' })).status, 400);
  assert.equal((await action(s.httpPort, { action: 'fault', id: '__proto__', value: true })).status, 400);
  assert.notEqual((await action(s.httpPort, { action: 'reset' }, { 'content-type': 'text/plain' })).status, 204);
  assert.ok((await request(s.httpPort, '/events', { headers: { host: 'evil.example' } })).status >= 400);
  for (const p of ['/../src/server.js', '/%2e%2e/src/server.js', '/three/..%2f..%2fpackage.json', '/..%5csrc%5cserver.js']) {
    assert.ok((await request(s.httpPort, p)).status >= 400, p);
  }
});
test('http: events stream snapshots', async (t) => {
  const s = await start(t);
  const snap = await new Promise((res) => {
    const r = http.get({ port: s.httpPort, host: '127.0.0.1', path: '/events' }, (m) => {
      let b = '';
      m.on('data', (d) => { b += d; const x = /data: ?(.*)\n\n/.exec(b); if (x) { r.destroy(); res(JSON.parse(x[1])); } });
    });
    r.on('error', () => {});
  });
  for (const k of ['t', 'pose', 'v', 'w', 'collided', 'world', 'range', 'fw', 'link', 'faults', 'commands', 'addresses', 'tcpPort']) assert.ok(k in snap, k);
});
test('core: reset does not make the encoders look faulty', () => {
  const sim = new Simulator({ enabledSensors: ['enc'] });
  sim.connect('x');
  for (let i = 0; i < 10; i++) { sim.receive('{"command":"DRIVE","v":0.5,"w":0,"ttl_ms":500}\n'); sim.step(100); }
  sim.step(1000);
  sim.reset();
  sim.step(3000);
  assert.equal(sim.snapshot().fw.sensors[2].status, 'ONLINE');
});
test('http: dropBox reports when there is no room', async (t) => {
  const s = await start(t);
  assert.equal((await action(s.httpPort, { action: 'dropBox' })).status, 204);
  assert.equal((await action(s.httpPort, { action: 'dropBox' })).status, 409);
});
