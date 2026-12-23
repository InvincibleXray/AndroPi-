import test from 'node:test';
import assert from 'node:assert/strict';
import net from 'node:net';
import http from 'node:http';
import { createCameraLink } from '../src/cameraLink.js';
import { startServer } from '../src/server.js';

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
async function until(fn, ms = 3000) {
  for (const end = Date.now() + ms; Date.now() < end; await sleep(10)) {
    const v = fn();
    if (v) return v;
  }
  assert.fail('timeout: ' + fn);
}

const makeJpeg = (tag, bodyLen = 32) => {
  const buf = Buffer.alloc(2 + bodyLen, tag & 0xff);
  buf[0] = 0xff;
  buf[1] = 0xd8;
  return buf;
};

async function connectCam(port) {
  const s = net.connect(port, '127.0.0.1');
  let raw = Buffer.alloc(0);
  const c = { s, messages: [], closed: false };

  const drain = () => {
    while (raw.length > 0) {
      const nl = raw.indexOf(0x0a);
      if (nl < 0) return;
      const line = raw.subarray(0, nl).toString('utf8');
      const header = JSON.parse(line);
      if (header.type === 'frame') {
        const end = nl + 1 + header.len;
        if (raw.length < end) return;
        const payload = Buffer.from(raw.subarray(nl + 1, end));
        raw = raw.subarray(end);
        c.messages.push({ header, payload });
      } else {
        raw = raw.subarray(nl + 1);
        c.messages.push({ header });
      }
    }
  };

  s.on('data', (chunk) => {
    raw = Buffer.concat([raw, chunk]);
    drain();
  });
  s.on('close', () => {
    c.closed = true;
  });
  s.on('error', () => {});
  c.send = (o) => s.write(JSON.stringify(o) + '\n');
  c.frames = () => c.messages.filter((m) => m.header.type === 'frame');
  c.idles = () => c.messages.filter((m) => m.header.type === 'idle');
  await new Promise((r) => s.once('connect', r));
  return c;
}

const request = (port, path, { method = 'GET', body, headers = {} } = {}) =>
  new Promise((res, rej) => {
    const r = http.request({ port, host: '127.0.0.1', path, method, headers }, (m) => {
      const chunks = [];
      m.on('data', (d) => chunks.push(d));
      m.on('end', () => res({ status: m.statusCode, text: Buffer.concat(chunks).toString('utf8') }));
    });
    r.on('error', rej);
    r.end(body);
  });

const action = (port, o) =>
  request(port, '/action', {
    method: 'POST',
    body: JSON.stringify(o),
    headers: { 'content-type': 'application/json' },
  });

// The page of this very start of the simulator: it knows the boot id from the snapshots.
const postEye = async (port, t, run, body, headers = { 'content-type': 'image/jpeg' }, boot = undefined) => {
  const id = boot ?? (await firstSnapshot(port)).boot;
  return request(port, `/eye?t=${t}&run=${run}&boot=${id}`, { method: 'POST', body, headers });
};

const firstSnapshot = (port) =>
  new Promise((res) => {
    const r = http.get({ port, host: '127.0.0.1', path: '/events' }, (m) => {
      let b = '';
      m.on('data', (d) => {
        b += d;
        const x = /data: ?(.*)\n\n/.exec(b);
        if (x) {
          r.destroy();
          res(JSON.parse(x[1]));
        }
      });
    });
    r.on('error', () => {});
  });

const start = (t) =>
  startServer({ tcpPort: 0, tcpHost: '127.0.0.1', httpPort: 0, cameraPort: 0 }).then((s) => {
    t.after(() => s.close());
    return s;
  });

test('snapshot.app shape and run counter', async (t) => {
  const s = await start(t);
  const snap = await firstSnapshot(s.httpPort);
  assert.equal(snap.run, 1);
  assert.ok(snap.app && typeof snap.app === 'object');
  assert.deepEqual(Object.keys(snap.app).sort(), ['belief', 'connected', 'fps', 'pageFps', 'remote']);
  assert.equal(snap.app.connected, false);
  assert.equal(snap.app.remote, null);
  assert.equal(snap.app.fps, 0);
  assert.equal(snap.app.pageFps, 0);
  assert.equal(snap.app.belief, null);

  assert.equal((await action(s.httpPort, { action: 'reset' })).status, 204);
  const snap2 = await firstSnapshot(s.httpPort);
  assert.equal(snap2.run, 2);
});

test('camera port sends idle on connect and frames back to back with exact bytes', async (t) => {
  const s = await start(t);
  const c = await connectCam(s.cameraPort);
  t.after(() => c.s.destroy());

  await until(() => c.idles().length >= 1);
  assert.deepEqual(c.idles()[0].header, { type: 'idle', sim: true, run: 1 });

  const snap1 = await firstSnapshot(s.httpPort);
  const jpg1 = makeJpeg(0x11, 128);
  assert.equal((await postEye(s.httpPort, snap1.t, snap1.run, jpg1)).status, 204);

  await sleep(70);
  const snap2 = await firstSnapshot(s.httpPort);
  assert.ok(snap2.t > snap1.t);
  const jpg2 = makeJpeg(0x22, 256);
  assert.equal((await postEye(s.httpPort, snap2.t, snap2.run, jpg2)).status, 204);

  await until(() => c.frames().length === 2);
  const [f1, f2] = c.frames();
  assert.equal(f1.header.sim, true);
  assert.equal(f1.header.run, 1);
  assert.equal(f1.header.seq, 1);
  assert.equal(f1.header.t_ms, snap1.t);
  assert.equal(f1.header.w, 640);
  assert.equal(f1.header.h, 480);
  assert.equal(f1.header.len, jpg1.length);
  assert.equal(f1.header.hfov_deg, 68);
  assert.equal(f1.header.vfov_deg, 53.69);
  assert.equal(f1.header.cam_height_m, 0.2);
  assert.equal(f1.header.mount_pitch_deg, 0);
  assert.equal(f1.header.cam_ahead_m, 0.02);
  assert.equal(f1.header.rover_width_m, 0.23);
  assert.equal(f1.header.rover_length_m, 0.22);
  assert.ok(Number.isFinite(f1.header.yaw_rate_dps));
  assert.equal(f1.header.gyro_yaw_deg, (snap1.pose.theta * 180) / Math.PI);
  assert.equal(f1.header.pitch_deg, 0);
  assert.equal(f1.header.roll_deg, 0);
  assert.ok(Number.isFinite(f1.header.fwd_accel_mps2));
  assert.ok(Number.isFinite(f1.header.lat_accel_mps2));
  assert.deepEqual(f1.payload, jpg1);

  assert.equal(f2.header.seq, 2);
  assert.equal(f2.header.t_ms, snap2.t);
  assert.equal(f2.header.len, jpg2.length);
  assert.deepEqual(f2.payload, jpg2);

  const appSnap = s.simulator.snapshot().app;
  assert.equal(appSnap.connected, true);
  assert.ok(appSnap.fps > 0);
  assert.ok(appSnap.pageFps > 0);
});

test('/eye validates host, content-type, size, JPEG header, integer query, and stale run/t', async (t) => {
  const s = await start(t);
  const snap = await firstSnapshot(s.httpPort);
  const jpg = makeJpeg(0x33, 64);

  assert.equal(
    (await postEye(s.httpPort, snap.t, snap.run, jpg, { host: 'evil.example', 'content-type': 'image/jpeg' })).status,
    403,
  );
  assert.equal(
    (await postEye(s.httpPort, snap.t, snap.run, jpg, { 'content-type': 'text/plain' })).status,
    415,
  );
  assert.equal(
    (await postEye(s.httpPort, snap.t, snap.run, Buffer.alloc(512 * 1024 + 1, 0xff))).status,
    413,
  );
  assert.equal(
    (await postEye(s.httpPort, snap.t, snap.run, Buffer.from('not-a-jpeg'))).status,
    400,
  );
  assert.equal((await postEye(s.httpPort, 'abc', snap.run, jpg)).status, 400);
  assert.equal((await postEye(s.httpPort, snap.t, '1.5', jpg)).status, 400);
  assert.equal((await postEye(s.httpPort, snap.t + 99999, snap.run, jpg)).status, 400);

  // First valid frame succeeds; repeating the same t is refused as stale.
  assert.equal((await postEye(s.httpPort, snap.t, snap.run, jpg)).status, 204);
  assert.equal((await postEye(s.httpPort, snap.t, snap.run, jpg)).status, 409);

  // Older t in the same run is refused.
  if (snap.t > 0) {
    assert.equal((await postEye(s.httpPort, snap.t - 1, snap.run, jpg)).status, 409);
  }

  // After reset, old run is refused with 409.
  await action(s.httpPort, { action: 'reset' });
  const snap2 = await firstSnapshot(s.httpPort);
  assert.equal(snap2.run, 2);
  assert.equal((await postEye(s.httpPort, snap2.t, 1, jpg)).status, 409);
  assert.equal((await postEye(s.httpPort, snap2.t, 2, jpg)).status, 204);
});

test('linkBlocked drops and refuses the camera port; newest phone wins', async (t) => {
  const s = await start(t);
  const a = await connectCam(s.cameraPort);
  await until(() => a.idles().length >= 1);

  const b = await connectCam(s.cameraPort);
  t.after(() => b.s.destroy());
  await until(() => a.closed && b.idles().length >= 1);
  assert.equal(s.simulator.snapshot().app.connected, true);

  assert.equal((await action(s.httpPort, { action: 'linkBlocked', value: true })).status, 204);
  await until(() => b.closed);
  assert.equal(s.simulator.snapshot().app.connected, false);

  const c = await connectCam(s.cameraPort);
  await until(() => c.closed);
  assert.equal(c.messages.length, 0);

  assert.equal((await action(s.httpPort, { action: 'linkBlocked', value: false })).status, 204);
  const d = await connectCam(s.cameraPort);
  t.after(() => d.s.destroy());
  await until(() => d.idles().length >= 1);
});

test('belief from an old run is ignored on camera port; overlong line destroys socket', async (t) => {
  const s = await start(t);
  const c = await connectCam(s.cameraPort);
  t.after(() => c.s.destroy());
  await until(() => c.idles().length >= 1);

  await sleep(60);
  await action(s.httpPort, { action: 'reset' });
  const snap2 = await firstSnapshot(s.httpPort);
  assert.equal(snap2.run, 2);

  c.send({
    type: 'belief',
    run: 1,
    t_ms: snap2.t,
    origin_t_ms: snap2.t,
    x: 0.2,
    y: 0.1,
    yaw_deg: 5,
    tracking: 'TRACKING',
    nav: 'IDLE',
    reason: 'old run',
    goal: null,
    path: [],
    cell_m: 0.25,
    occ: [],
    free: [],
  });
  await sleep(60);
  assert.equal(s.simulator.snapshot().app.belief, null);

  c.send({
    type: 'belief',
    run: 2,
    t_ms: snap2.t,
    origin_t_ms: snap2.t,
    x: 0.2,
    y: 0.1,
    yaw_deg: 5,
    tracking: 'TRACKING',
    nav: 'IDLE',
    reason: 'new run',
    goal: null,
    path: [],
    cell_m: 0.25,
    occ: [],
    free: [],
  });
  await until(() => s.simulator.snapshot().app.belief !== null);
  assert.equal(s.simulator.snapshot().app.belief.reason, 'new run');

  // Line longer than 64 KB destroys the socket.
  c.s.write('a'.repeat(64 * 1024 + 1) + '\n');
  await until(() => c.closed);
});

test('camera link drops frames when socket writableLength exceeds 400 KB', async (t) => {
  let serverReady = false;
  const link = createCameraLink({
    getRun: () => 1,
    isBlocked: () => false,
    onConnect: () => {
      serverReady = true;
    },
    onDisconnect: () => {},
    onBelief: () => {},
  });
  await new Promise((r) => link.server.listen(0, '127.0.0.1', r));
  const { port } = link.server.address();
  const client = net.connect(port, '127.0.0.1');
  client.on('error', () => {});
  await new Promise((r) => client.once('connect', r));
  await until(() => serverReady);
  client.pause();
  t.after(async () => {
    client.destroy();
    link.destroyAll();
    await new Promise((r) => link.server.close(r));
  });

  const big = makeJpeg(0x44, 300 * 1024);
  const snap = { run: 1, t: 100, v: 0, pose: { x: 0, y: 0, theta: 0 }, w: 0, fwdAccel: 0 };
  let dropped = false;
  for (let i = 0; i < 100; i++) {
    if (!link.sendFrame(big, snap)) {
      dropped = true;
      break;
    }
  }
  assert.equal(dropped, true);
});

test('gyro lines come also without pictures and follow the rover', async (t) => {
  const s = await start(t);
  const c = await connectCam(s.cameraPort);
  t.after(() => c.s.destroy());
  const gyros = () => c.messages.filter((m) => m.header.type === 'gyro').map((m) => m.header);
  await until(() => gyros().length >= 5);
  const [a, b] = [gyros()[0], gyros()[4]];
  assert.deepEqual(Object.keys(a).sort(), ['gyro_yaw_deg', 'run', 'sim', 't_ms', 'type']);
  assert.equal(a.sim, true);
  assert.equal(a.run, 1);
  assert.ok(b.t_ms > a.t_ms);
  const snap = await firstSnapshot(s.httpPort);
  assert.ok(Math.abs(b.gyro_yaw_deg - (snap.pose.theta * 180) / Math.PI) < 1e-6);
});

test('a page from before a restart cannot send its pictures', async (t) => {
  const s = await start(t);
  const c = await connectCam(s.cameraPort);
  t.after(() => c.s.destroy());
  const snap = await firstSnapshot(s.httpPort);
  const old = await postEye(s.httpPort, snap.t, snap.run, makeJpeg(0x33), undefined, 'another-start');
  assert.equal(old.status, 409);
  assert.equal(c.frames().length, 0);
  assert.equal((await postEye(s.httpPort, snap.t, snap.run, makeJpeg(0x34))).status, 204);
  await until(() => c.frames().length === 1);
});

test('a shaking camera reports its tilt with the picture', async (t) => {
  const s = await start(t);
  const c = await connectCam(s.cameraPort);
  t.after(() => c.s.destroy());
  await action(s.httpPort, { action: 'condition', id: 'shake', value: true });
  const snap = await firstSnapshot(s.httpPort);
  assert.equal((await postEye(s.httpPort, snap.t, snap.run, makeJpeg(0x35))).status, 204);
  await until(() => c.frames().length === 1);
  assert.equal(c.frames()[0].header.pitch_deg, snap.cam.pitchDeg);
});
