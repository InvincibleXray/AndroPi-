import test from 'node:test';
import assert from 'node:assert/strict';
import { FirmwareSim, CONFIG } from '../src/firmware.js';

const LEVEL = { pitch: 0, roll: 0, ax: 0, ay: 0, az: 1 };
function rig(opts = {}) {
  const fw = new FirmwareSim({ now: 0, ...opts });
  const r = { now: 0, fw, readings: {}, lines: [] };
  r.run = (ms, each) => {
    const out = [];
    for (let end = r.now + ms; r.now < end;) {
      r.now += 5;
      each?.(r);
      out.push(...fw.tick(r.now, r.readings));
    }
    r.lines.push(...out);
    return out.map((l) => JSON.parse(l));
  };
  r.send = (o) => fw.receive(JSON.stringify(o) + '\n', r.now);
  r.drive = (v, w = 0, ttl = 1000, seq) => r.send({ command: 'DRIVE', type: 'DRIVE', v, w, ttl_ms: ttl, ...(seq ? { seq } : {}) });
  r.duty = () => [fw.state.dutyL, fw.state.dutyR];
  fw.connect(0);
  return r;
}
const telem = (ls) => ls.filter((l) => 'uptime_ms' in l);
const caps = (ls) => ls.filter((l) => l.type === 'CAPS');

test('constants match config.h', () => {
  assert.equal(CONFIG.WATCHDOG_TIMEOUT_MS, 1500);
  assert.equal(CONFIG.PWM_SLEW_STEP, 25);
  assert.equal(CONFIG.PWM_MIN_THRESHOLD, 45);
  assert.equal(CONFIG.SENSOR_REFLEX_STOP_M, 0.15);
});

test('CAPS on connect: order, defaults, sim marker', () => {
  const c = caps(rig().run(200));
  assert.equal(c.length, 1);
  assert.deepEqual(c[0].sensors.map((s) => s.id), ['us_front', 'tof_front', 'enc', 'imu_ext']);
  assert.ok(c[0].sensors.every((s) => s.enabled === false));
  assert.equal(c[0].sensors[2].status, 'UNVERIFIED');
  assert.equal(c[0].sim, true);
  assert.equal(c[0].fw, '1.2.0');
  assert.equal(c[0].proto, '1.2');
  assert.equal(c[0].reflex_stop_m, 0.15);
});

test('telemetry is 10 Hz, marked sim, physical estop always false', () => {
  const t = telem(rig().run(2000));
  assert.ok(t.length >= 19 && t.length <= 20, `got ${t.length}`);
  for (const l of t) {
    assert.equal(l.sim, true);
    assert.equal(l.estop, false);
    assert.equal('type' in l, false);
    assert.equal('ultrasonic_front' in l, false);
    assert.equal('imu_pitch' in l, false);
  }
});

test('straight drive mapping: 0.25 / 0.5 / 1.0 m/s -> 64 / 128 / 255', () => {
  for (const [v, pwm] of [[0.25, 64], [0.5, 128], [1.0, 255], [5, 255], [-0.5, -128]]) {
    const r = rig();
    r.drive(v);
    r.run(400);
    assert.deepEqual(r.duty(), [pwm, pwm]);
  }
});

test('low speed is raised to the 45 deadband', () => {
  const r = rig();
  r.drive(0.1);
  r.run(300);
  assert.deepEqual(r.duty(), [45, 45]);
});

test('acceleration ramps 25 per 20 ms; slowing down is immediate', () => {
  const r = rig();
  r.drive(1.0);
  r.run(60);
  assert.ok(r.duty()[0] > 0 && r.duty()[0] <= 75, `ramp ${r.duty()[0]}`);
  r.run(400);
  assert.equal(r.duty()[0], 255);
  r.drive(0.25);
  r.run(25);
  assert.equal(r.duty()[0], 64);
});

test('reversal passes through zero', () => {
  const r = rig();
  r.drive(1.0);
  r.run(400);
  r.drive(-1.0);
  const seen = [];
  r.run(60, () => seen.push(r.duty()[0]));
  assert.ok(seen.includes(0), seen.join());
  r.run(400);
  assert.equal(r.duty()[0], -255);
});

test('positive w turns left, pivot uses the minimum PWM floor', () => {
  const r = rig();
  r.drive(0, 0.8);
  r.run(300);
  assert.deepEqual(r.duty(), [-100, 100]);
});

test('curve keeps its ratio when saturated', () => {
  const r = rig();
  r.drive(1.0, 2.0);
  r.run(400);
  assert.equal(r.duty()[1], 255);
  assert.equal(r.duty()[0], Math.round((0.8 / 1.2) * 255));
});

test('CONFIG changes track width and pivot floor, with clamps', () => {
  const r = rig();
  r.send({ command: 'CONFIG', track_width: 9, pivot_min_pwm: 10 });
  assert.equal(r.fw.state.trackWidthM, 0.6);
  assert.equal(r.fw.state.pivotMinPwm, 45);
  r.send({ command: 'CONFIG', track_width: 0.3, pivot_min_pwm: 140 });
  r.drive(0, 0.8);
  r.run(300);
  assert.deepEqual(r.duty(), [-140, 140]);
});

test('DRIVE stops when its ttl expires; PING does not extend it', () => {
  const r = rig();
  r.drive(0.5, 0, 300);
  r.run(280);
  assert.equal(r.duty()[0], 128);
  r.send({ command: 'PING' });
  r.run(40);
  assert.deepEqual(r.duty(), [0, 0]);
  assert.equal(r.fw.state.roverState, 'STOPPED');
});

test('ttl is clamped to 100..1000 ms', () => {
  const a = rig();
  a.drive(0.5, 0, 1);
  a.run(90);
  assert.notEqual(a.duty()[0], 0);
  a.run(30);
  assert.equal(a.duty()[0], 0);
  const b = rig();
  b.drive(0.5, 0, 60000);
  b.run(990);
  assert.equal(b.duty()[0], 128);
  b.run(30);
  assert.equal(b.duty()[0], 0);
});

test('legacy MOVE runs until the 1.5 s watchdog', () => {
  const r = rig();
  r.send({ command: 'SET_SPEED', value: 0.5 });
  r.send({ command: 'MOVE_FORWARD', value: 0 });
  r.run(1490);
  assert.equal(r.duty()[0], 128);
  r.run(30);
  assert.equal(r.duty()[0], 0);
});

test('legacy turn commands pivot', () => {
  const l = rig();
  l.send({ command: 'TURN_LEFT' });
  l.run(300);
  assert.deepEqual(l.duty(), [-100, 100]);
  const t = rig();
  t.send({ cmd: 'right' });
  t.run(300);
  assert.deepEqual(t.duty(), [100, -100]);
});

test('E-STOP is immediate, latches, and refuses every motion command', () => {
  const r = rig();
  r.drive(1.0);
  r.run(400);
  r.send({ command: 'EMERGENCY_STOP', type: 'EMERGENCY_STOP', value: 1, seq: 7 });
  assert.deepEqual(r.duty(), [0, 0]);
  for (const c of [{ command: 'DRIVE', v: 1, w: 0 }, { command: 'MOVE_FORWARD', value: 1 }, { command: 'MOVE_BACKWARD', value: 1 },
    { command: 'TURN_LEFT' }, { command: 'TURN_RIGHT' }, { command: 'STEER', value: 1 }, { command: 'STOP' }]) {
    r.send(c);
    const t = telem(r.run(200));
    assert.deepEqual(r.duty(), [0, 0], c.command);
    assert.ok(t.every((l) => l.estop_latched === true));
  }
  r.send({ command: 'CLEAR_ESTOP' });
  assert.equal(r.fw.state.estopLatched, false);
  r.run(200);
  assert.deepEqual(r.duty(), [0, 0], 'clearing must not restart motion');
  r.drive(0.5);
  r.run(300);
  assert.equal(r.duty()[0], 128);
});

test('E-STOP latch survives disconnect and reconnect', () => {
  const r = rig();
  r.send({ command: 'ESTOP' });
  r.fw.disconnect(r.now);
  r.fw.connect(r.now);
  assert.equal(telem(r.run(200))[0].estop_latched, true);
});

test('seq is reported only for applied commands', () => {
  const r = rig();
  r.drive(0.5, 0, 1000, 42);
  assert.equal(telem(r.run(150)).at(-1).seq, 42);
  r.send({ command: 'ESTOP', seq: 43 });
  r.drive(0.5, 0, 1000, 44);
  assert.equal(telem(r.run(150)).at(-1).seq, 43);
});

test('disconnect stops the motors at once and sends nothing', () => {
  const r = rig();
  r.drive(1.0);
  r.run(300);
  r.fw.disconnect(r.now);
  assert.deepEqual(r.duty(), [0, 0]);
  assert.equal(r.run(500).length, 0);
});

test('malformed input never throws; malformed DRIVE stops', () => {
  const r = rig();
  r.drive(0.5);
  r.run(200);
  for (const s of ['garbage\n', '{"command":\n', '{"command":"NOPE"}\n', '\n\r\n', '{"type":""}\n', '{"command":"SENSOR_ENABLE"}\n']) r.fw.receive(s, r.now);
  assert.equal(r.duty()[0], 128);
  r.fw.receive('{"command":"DRIVE","v":"x"}\n', r.now);
  assert.deepEqual(r.duty(), [0, 0]);
});

test('split and joined packets are handled', () => {
  const r = rig();
  const s = '{"command":"DRIVE","v":0.5,"w":0,"ttl_ms":1000}\n';
  for (const ch of s) r.fw.receive(ch, r.now);
  r.run(300);
  assert.equal(r.duty()[0], 128);
  r.fw.receive(s + '{"command":"STOP"}\r\n', r.now);
  assert.deepEqual(r.duty(), [0, 0]);
});

test('an over-long line is dropped and the next command still works', () => {
  const r = rig();
  r.fw.receive('{"command":"DRIVE","v":1,"pad":"' + 'x'.repeat(250) + '"}\n', r.now);
  r.run(100);
  assert.deepEqual(r.duty(), [0, 0]);
  r.drive(0.5);
  r.run(300);
  assert.equal(r.duty()[0], 128);
});

test('front reflex refuses forward, allows reverse and turning', () => {
  const r = rig({ enabledSensors: ['us_front'] });
  r.readings = { us: { m: 1.0 } };
  r.run(300);
  r.drive(0.5);
  r.run(300);
  assert.equal(r.duty()[0], 128);
  r.readings = { us: { m: 0.14 } };
  r.run(120);
  assert.deepEqual(r.duty(), [0, 0]);
  r.drive(0.5);
  r.run(100);
  assert.deepEqual(r.duty(), [0, 0]);
  r.drive(-0.5);
  r.run(300);
  assert.equal(r.duty()[0], -128);
  r.drive(0, 0.8);
  r.run(300);
  assert.deepEqual(r.duty(), [-100, 100]);
});

test('reflex ignores a disabled sensor', () => {
  const r = rig();
  r.readings = { us: { m: 0.05 } };
  r.run(300);
  r.drive(0.5);
  r.run(300);
  assert.equal(r.duty()[0], 128);
});

test('SENSOR_ENABLE changes telemetry and answers with CAPS', () => {
  const r = rig();
  r.readings = { us: { m: 1.234 }, imu: LEVEL };
  assert.ok(telem(r.run(500)).every((l) => !('ultrasonic_front' in l)));
  r.send({ command: 'SENSOR_ENABLE', type: 'SENSOR_ENABLE', id: 'US_FRONT', on: true });
  r.send({ command: 'SENSOR_ENABLE', type: 'SENSOR_ENABLE', id: 'imu_ext', on: true });
  const ls = r.run(500);
  assert.equal(caps(ls).at(-1).sensors[0].enabled, true);
  const last = telem(ls).at(-1);
  assert.equal(last.ultrasonic_front, 1.23);
  assert.equal(last.imu_pitch, 0);
  assert.equal(last.imu_az, 1);
  r.send({ command: 'SENSOR_ENABLE', id: 'us_front', on: false });
  assert.equal('ultrasonic_front' in telem(r.run(300)).at(-1), false);
});

test('GET_CAPS resends CAPS', () => {
  const r = rig();
  r.run(300);
  assert.equal(caps(r.run(300)).length, 0);
  r.send({ command: 'GET_CAPS' });
  assert.equal(caps(r.run(50)).length, 1);
});

test('nothing in range: ONLINE but the range value disappears', () => {
  const r = rig({ enabledSensors: ['us_front'] });
  r.readings = { us: { m: 2 } };
  r.run(300);
  r.readings = { us: { m: null } };
  const t = telem(r.run(700)).at(-1);
  assert.equal('ultrasonic_front' in t, false);
  assert.equal(r.fw.state.sensors[0].status, 'ONLINE');
});

test('unplugged ultrasonic goes ABSENT, replugged comes back', () => {
  const r = rig({ enabledSensors: ['us_front'] });
  r.readings = { us: { m: 2 } };
  r.run(300);
  r.readings = {};
  r.run(500);
  assert.equal(r.fw.state.sensors[0].status, 'ABSENT');
  r.readings = { us: { m: 2 } };
  r.run(2200);
  assert.equal(r.fw.state.sensors[0].status, 'ONLINE');
});

test('encoders verify only after the wheels really move', () => {
  const r = rig({ enabledSensors: ['enc'] });
  const enc = { l: 0, r: 0 };
  r.readings = { enc };
  let t = telem(r.run(1000)).at(-1);
  assert.equal(t.enc_ok, false);
  r.drive(0.5);
  t = telem(r.run(900, () => { enc.l += 2; enc.r += 2; })).at(-1);
  assert.equal(t.enc_ok, true);
  assert.ok(t.enc_l > 0);
  assert.equal(r.fw.state.sensors[2].status, 'ONLINE');
});

test('encoder ticks while idle are treated as a fault, OFF/ON retries', () => {
  const r = rig({ enabledSensors: ['enc'] });
  const enc = { l: 0, r: 0 };
  r.readings = { enc };
  r.run(3000, () => { enc.l += 1; });
  assert.equal(r.fw.state.sensors[2].status, 'FAULT');
  r.send({ command: 'SENSOR_ENABLE', id: 'enc', on: false });
  r.send({ command: 'SENSOR_ENABLE', id: 'enc', on: true });
  assert.equal(r.fw.state.sensors[2].status, 'UNVERIFIED');
});

test('slow driving (PWM below the verify level) is not encoder noise', () => {
  const r = rig({ enabledSensors: ['enc'] });
  const enc = { l: 0, r: 0 };
  r.readings = { enc };
  for (let i = 0; i < 8; i++) { r.drive(0.25); r.run(500, () => { enc.l += 1; enc.r += 1; }); }
  assert.ok(r.duty().every((d) => d > 0 && d < CONFIG.ENC_VERIFY_MIN_PWM), `duty ${r.duty()}`);
  assert.equal(r.fw.state.sensors[2].status, 'UNVERIFIED');
  r.drive(0.5);
  r.run(500, () => { enc.l += 2; enc.r += 2; });
  assert.equal(r.fw.state.sensors[2].status, 'ONLINE');
});

test('slow driving never hides real noise after the stop', () => {
  const r = rig({ enabledSensors: ['enc'] });
  const enc = { l: 0, r: 0 };
  r.readings = { enc };
  for (let i = 0; i < 4; i++) { r.drive(0.25); r.run(500, () => { enc.l += 1; enc.r += 1; }); }
  assert.notEqual(r.fw.state.sensors[2].status, 'FAULT');
  r.run(3500, () => { enc.l += 1; });
  assert.equal(r.fw.state.sensors[2].status, 'FAULT');
});

test('dead encoders become ABSENT after driving', () => {
  const r = rig({ enabledSensors: ['enc'] });
  r.readings = { enc: { l: 0, r: 0 } };
  for (let i = 0; i < 5; i++) { r.drive(0.5); r.run(500); }
  assert.equal(r.fw.state.sensors[2].status, 'ABSENT');
});
