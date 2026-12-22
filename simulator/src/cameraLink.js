import net from 'node:net';
import { performance } from 'node:perf_hooks';
import { ROBOT } from './physics.js';

export const CAMERA_WIDTH = 640;
export const CAMERA_HEIGHT = 480;
export const HFOV_DEG = 68;
export const VFOV_DEG = 53.69;
export const CAM_HEIGHT_M = 0.2;
export const MOUNT_PITCH_DEG = 0;
/** Lens ahead of the point the rover turns around. */
export const CAM_AHEAD_M = 0.02;
/** Where a phone can sit on a small rover. The tilt is positive looking down. */
export const MOUNT_LIMITS = Object.freeze({ heightM: [0.08, 0.5], pitchDeg: [-10, 30], aheadM: [-0.1, 0.2] });

export const MAX_CAMERA_BACKLOG = 400 * 1024;
export const MAX_LINE_BYTES = 64 * 1024;
export const IDLE_INTERVAL_MS = 1000;
const IDLE_CHECK_MS = 200;
export const GYRO_INTERVAL_MS = 20;
const FPS_WINDOW_MS = 2000;
const RAD_TO_DEG = 180 / Math.PI;

class RateCounter {
  constructor(windowMs = FPS_WINDOW_MS) {
    this._windowMs = windowMs;
    this._times = [];
  }

  record(now = performance.now()) {
    this._times.push(now);
    this._prune(now);
  }

  rate(now = performance.now()) {
    this._prune(now);
    return this._times.length / (this._windowMs / 1000);
  }

  _prune(now) {
    const cutoff = now - this._windowMs;
    while (this._times.length > 0 && this._times[0] < cutoff) {
      this._times.shift();
    }
  }
}

export function createCameraLink({ getRun, getGyro, isBlocked, onConnect, onDisconnect, onBelief }) {
  const sockets = new Set();
  let currentSocket = null;
  let closed = false;
  let seq = 0;
  let lastSentMs = 0;
  const sentRate = new RateCounter(FPS_WINDOW_MS);
  const pageRate = new RateCounter(FPS_WINDOW_MS);

  const sendIdle = (socket) => {
    if (!socket || socket.destroyed || !socket.writable) return false;
    if (socket.writableLength > MAX_CAMERA_BACKLOG) return false;
    lastSentMs = performance.now();
    socket.write(JSON.stringify({ type: 'idle', sim: true, run: getRun() }) + '\n');
    return true;
  };

  const idleTimer = setInterval(() => {
    if (!currentSocket) return;
    if (performance.now() - lastSentMs >= IDLE_INTERVAL_MS) {
      sendIdle(currentSocket);
    }
  }, IDLE_CHECK_MS);
  idleTimer.unref?.();

  // A phone reads its own gyro all the time, not only when a picture arrives.
  const gyroTimer = setInterval(() => {
    const socket = currentSocket;
    if (!getGyro || !socket || socket.destroyed || !socket.writable || socket.writableLength > 0) return;
    const g = getGyro();
    socket.write(JSON.stringify({ type: 'gyro', sim: true, run: g.run, t_ms: g.t, gyro_yaw_deg: g.theta * RAD_TO_DEG }) + '\n');
  }, GYRO_INTERVAL_MS);
  gyroTimer.unref?.();

  const server = net.createServer((socket) => {
    socket.setNoDelay(true);
    if (closed || isBlocked()) {
      socket.destroy();
      return;
    }

    sockets.add(socket);
    const prev = currentSocket;
    currentSocket = socket;
    if (prev) prev.destroy();

    const remote = socket.remoteAddress ? `${socket.remoteAddress}:${socket.remotePort}` : null;
    onConnect?.(remote);
    sendIdle(socket);

    let rxChunks = [];
    let rxBytes = 0;

    socket.on('data', (chunk) => {
      if (currentSocket !== socket) return;
      let offset = 0;
      while (offset < chunk.length) {
        const nl = chunk.indexOf(0x0a, offset);
        if (nl < 0) {
          const rem = chunk.subarray(offset);
          if (rxBytes + rem.length > MAX_LINE_BYTES) {
            socket.destroy();
            return;
          }
          rxChunks.push(rem);
          rxBytes += rem.length;
          return;
        }
        const seg = chunk.subarray(offset, nl);
        if (rxBytes + seg.length > MAX_LINE_BYTES) {
          socket.destroy();
          return;
        }
        const lineBuf = rxChunks.length === 0 ? seg : Buffer.concat([...rxChunks, seg]);
        rxChunks = [];
        rxBytes = 0;
        offset = nl + 1;
        const trimmed =
          lineBuf.length > 0 && lineBuf[lineBuf.length - 1] === 0x0d
            ? lineBuf.subarray(0, lineBuf.length - 1)
            : lineBuf;
        if (trimmed.length > 0) onBelief?.(trimmed.toString('utf8'));
      }
    });

    const cleanup = () => {
      sockets.delete(socket);
      if (currentSocket === socket) {
        currentSocket = null;
        onDisconnect?.();
      }
    };
    socket.on('close', cleanup);
    socket.on('error', cleanup);
  });

  const dropCurrent = () => {
    if (!currentSocket) return;
    const old = currentSocket;
    currentSocket = null;
    old.destroy();
    onDisconnect?.();
  };

  const sendFrame = (jpegBuf, snap) => {
    pageRate.record();
    const socket = currentSocket;
    if (!socket || socket.destroyed || !socket.writable) return false;
    if (socket.writableLength > MAX_CAMERA_BACKLOG) return false;

    const header = {
      type: 'frame',
      sim: true,
      run: snap.run,
      seq: ++seq,
      t_ms: snap.t,
      w: CAMERA_WIDTH,
      h: CAMERA_HEIGHT,
      len: jpegBuf.length,
      hfov_deg: HFOV_DEG,
      vfov_deg: VFOV_DEG,
      cam_height_m: snap.mount?.heightM ?? CAM_HEIGHT_M,
      mount_pitch_deg: snap.mount?.pitchDeg ?? MOUNT_PITCH_DEG,
      cam_ahead_m: snap.mount?.aheadM ?? CAM_AHEAD_M,
      rover_width_m: 2 * ROBOT.radius,
      rover_length_m: 2 * ROBOT.radius,
      yaw_rate_dps: snap.w * RAD_TO_DEG,
      // A phone gyro runs at ~200 Hz: its samples added up give the turn also between pictures.
      gyro_yaw_deg: snap.pose.theta * RAD_TO_DEG,
      pitch_deg: snap.cam?.pitchDeg ?? 0,
      roll_deg: snap.cam?.rollDeg ?? 0,
      pitch_rate_dps: snap.cam?.pitchRateDps ?? 0,
      roll_rate_dps: snap.cam?.rollRateDps ?? 0,
      fwd_accel_mps2: snap.fwdAccel,
      lat_accel_mps2: snap.v * snap.w,
    };

    lastSentMs = performance.now();
    sentRate.record(lastSentMs);
    socket.write(Buffer.from(JSON.stringify(header) + '\n', 'utf8'));
    socket.write(jpegBuf);
    return true;
  };

  const stats = () => {
    const now = performance.now();
    return { fps: sentRate.rate(now), pageFps: pageRate.rate(now) };
  };

  const destroyAll = () => {
    closed = true;
    clearInterval(idleTimer);
    clearInterval(gyroTimer);
    currentSocket = null;
    for (const s of sockets) s.destroy();
    sockets.clear();
  };

  return { server, sendFrame, dropCurrent, stats, destroyAll };
}
