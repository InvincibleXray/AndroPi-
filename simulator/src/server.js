import { randomUUID } from 'node:crypto';
import fs from 'node:fs/promises';
import http from 'node:http';
import net from 'node:net';
import os from 'node:os';
import path from 'node:path';
import { performance } from 'node:perf_hooks';
import { fileURLToPath } from 'node:url';
import { createCameraLink } from './cameraLink.js';
import { Simulator } from './simulator.js';

const HERE = path.dirname(fileURLToPath(import.meta.url));
const DEFAULT_PUBLIC_DIR = path.resolve(HERE, '../public');
const DEFAULT_THREE_DIR = path.resolve(HERE, '../node_modules/three');

const LOOP_INTERVAL_MS = 10;
const SSE_INTERVAL_MS = 50;
const MAX_CATCHUP_MS = 250;
const MAX_ACTION_BYTES = 4096;
const MAX_EYE_BYTES = 512 * 1024;
const SNAPSHOT_RING_MS = 3000;
const MAX_TCP_BACKLOG = 64 * 1024;
const MAX_SSE_BACKLOG = 256 * 1024;

const INT_RE = /^-?\d+$/;
const ALLOWED_HOST_RE = /^(?:localhost|127\.0\.0\.1)(?::\d{1,5})?$/i;
const VALID_FAULTS = new Set(['us_front', 'tof_front', 'enc', 'imu_ext']);
const MIME_TYPES = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.mjs': 'text/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.svg': 'image/svg+xml',
  '.png': 'image/png',
  '.jpg': 'image/jpeg',
  '.jpeg': 'image/jpeg',
  '.wasm': 'application/wasm',
};

export function getLanAddresses() {
  const out = [];
  for (const entries of Object.values(os.networkInterfaces())) {
    if (!entries) continue;
    for (const info of entries) {
      if (info.family === 'IPv4' && !info.internal) out.push(info.address);
    }
  }
  return out;
}

function listen(server, port, host) {
  return new Promise((resolve, reject) => {
    const onError = (err) => {
      err.port ??= port;
      reject(err);
    };
    server.once('error', onError);
    server.listen(port, host, () => {
      server.removeListener('error', onError);
      resolve(server.address());
    });
  });
}

function closeServer(server) {
  return new Promise((resolve) => {
    if (!server.listening) return resolve();
    server.close(() => resolve());
  });
}

function sendStatus(res, status, message = '') {
  res.writeHead(status, { 'content-type': 'text/plain; charset=utf-8' });
  res.end(message);
}

function isAllowedHost(host) {
  return typeof host === 'string' && ALLOWED_HOST_RE.test(host);
}

function readBody(req, maxBytes) {
  return new Promise((resolve, reject) => {
    const chunks = [];
    let size = 0;
    let done = false;

    const fail = (status, msg) => {
      if (done) return;
      done = true;
      reject({ status, msg });
    };

    req.on('data', (chunk) => {
      if (done) return;
      size += chunk.length;
      if (size > maxBytes) {
        fail(413, 'Body too large');
        return;
      }
      chunks.push(chunk);
    });

    req.on('end', () => {
      if (done) return;
      done = true;
      resolve(Buffer.concat(chunks));
    });

    req.on('error', () => fail(400, 'Read error'));
  });
}

async function readJsonBody(req) {
  const buf = await readBody(req, MAX_ACTION_BYTES);
  try {
    return JSON.parse(buf.toString('utf8'));
  } catch {
    throw { status: 400, msg: 'Invalid JSON' };
  }
}

function resolveStaticPath(rawUrl, publicDir, threeDir) {
  const qIdx = rawUrl.indexOf('?');
  const rawPath = qIdx >= 0 ? rawUrl.slice(0, qIdx) : rawUrl;
  let decoded;
  try {
    decoded = decodeURIComponent(rawPath);
  } catch {
    return null;
  }
  if (!decoded.startsWith('/') || decoded.includes('\0') || decoded.includes('\\')) {
    return null;
  }
  const segments = decoded.split('/');
  if (segments.some((s) => s === '..')) return null;

  let baseDir = publicDir;
  let rel;
  if (decoded === '/') {
    rel = 'index.html';
  } else if (decoded.startsWith('/three/')) {
    baseDir = threeDir;
    rel = decoded.slice('/three/'.length);
  } else {
    rel = decoded.slice(1);
  }
  if (!rel) return null;

  const root = path.resolve(baseDir);
  const full = path.resolve(root, rel);
  if (full !== root && !full.startsWith(root + path.sep)) return null;
  return full;
}

export async function startServer({
  tcpPort = 8080,
  tcpHost = '0.0.0.0',
  httpPort = 8090,
  cameraPort = tcpPort === 0 ? 0 : 8091,
  publicDir = DEFAULT_PUBLIC_DIR,
  threeDir = DEFAULT_THREE_DIR,
} = {}) {
  const simulator = new Simulator();
  simulator.addresses = getLanAddresses();

  const tcpSockets = new Set();
  const sseClients = new Set();
  const snapshotRing = [];
  let currentSocket = null;
  let lastEyeRun = null;
  let lastEyeT = -1;
  let closed = false;

  const cameraLink = createCameraLink({
    getRun: () => simulator.run,
    getGyro: () => ({ run: simulator.run, t: Math.trunc(simulator.now), theta: simulator.physics.pose.theta }),
    isBlocked: () => simulator.snapshot().link.blocked,
    onConnect: (remote) => simulator.cameraConnect(remote),
    onDisconnect: () => simulator.cameraDisconnect(),
    onBelief: (line) => simulator.receiveBelief(line),
  });
  simulator.appStatsProvider = () => cameraLink.stats();

  /** Changes with every start: a page from an earlier start runs old code and must load again. */
  const boot = randomUUID();
  const recordSnapshot = () => {
    const snap = { ...simulator.snapshot(), boot };
    const entry = {
      run: snap.run,
      t: snap.t,
      pose: snap.pose,
      v: snap.v,
      w: snap.w,
      fwdAccel: simulator.fwdAccel(),
      cam: snap.cam,
      mount: snap.mount,
    };
    const last = snapshotRing[snapshotRing.length - 1];
    if (last && last.run === entry.run && last.t === entry.t) {
      snapshotRing[snapshotRing.length - 1] = entry;
    } else {
      snapshotRing.push(entry);
    }
    const cutoff = entry.t - SNAPSHOT_RING_MS;
    while (snapshotRing.length > 1 && snapshotRing[0].t < cutoff) {
      snapshotRing.shift();
    }
    return snap;
  };

  const findSnapshot = (run, t) => {
    for (let i = snapshotRing.length - 1; i >= 0; i--) {
      const e = snapshotRing[i];
      if (e.run === run && e.t === t) return e;
    }
    return null;
  };

  const dropCurrentSocket = () => {
    if (!currentSocket) return;
    const old = currentSocket;
    currentSocket = null;
    old.destroy();
    simulator.disconnect();
  };

  const applyAction = (body) => {
    if (!body || typeof body !== 'object' || Array.isArray(body)) return false;
    switch (body.action) {
      case 'reset':
        simulator.reset();
        recordSnapshot();
        return true;
      case 'room': {
        const done = typeof body.id === 'string' && simulator.setRoom(body.id);
        recordSnapshot();
        return done;
      }
      case 'dropBox':
        return simulator.dropBox() || 'No free space ahead';
      case 'clearBoxes':
        simulator.clearBoxes();
        return true;
      case 'linkBlocked':
        if (typeof body.value !== 'boolean') return false;
        simulator.setLinkBlocked(body.value);
        if (body.value) {
          dropCurrentSocket();
          cameraLink.dropCurrent();
        }
        return true;
      case 'fault':
        if (typeof body.id !== 'string' || !VALID_FAULTS.has(body.id)) return false;
        if (typeof body.value !== 'boolean') return false;
        return simulator.setFault(body.id, body.value);
      case 'condition': {
        if (typeof body.id !== 'string' || typeof body.value !== 'boolean') return false;
        const done = simulator.setCondition(body.id, body.value);
        recordSnapshot();
        return done;
      }
      case 'shakeStrength': {
        const done = simulator.setShakeStrength(body.value);
        recordSnapshot();
        return done;
      }
      case 'mount': {
        const done = simulator.setMount(body.heightM, body.pitchDeg, body.aheadM);
        recordSnapshot();
        return done;
      }
      default:
        return false;
    }
  };

  const tcpServer = net.createServer((socket) => {
    socket.setNoDelay(true);
    if (closed || simulator.snapshot().link.blocked) {
      socket.destroy();
      return;
    }

    tcpSockets.add(socket);
    const prev = currentSocket;
    currentSocket = socket;
    if (prev) prev.destroy();

    const remote = socket.remoteAddress ? `${socket.remoteAddress}:${socket.remotePort}` : null;
    simulator.connect(remote);

    socket.on('data', (chunk) => {
      if (currentSocket === socket) simulator.receive(chunk.toString('utf8'));
    });

    const onDisconnect = () => {
      tcpSockets.delete(socket);
      if (currentSocket === socket) {
        currentSocket = null;
        simulator.disconnect();
      }
    };
    socket.on('close', onDisconnect);
    socket.on('error', onDisconnect);
  });

  const handleEvents = (req, res) => {
    res.writeHead(200, {
      'content-type': 'text/event-stream; charset=utf-8',
      'cache-control': 'no-cache',
      connection: 'keep-alive',
    });
    res.write(`data: ${JSON.stringify(recordSnapshot())}\n\n`);
    sseClients.add(res);
    const cleanup = () => sseClients.delete(res);
    req.on('close', cleanup);
    res.on('error', cleanup);
  };

  const handleEye = async (req, res, rawUrl) => {
    const ct = (req.headers['content-type'] ?? '').split(';')[0].trim().toLowerCase();
    if (ct !== 'image/jpeg') {
      sendStatus(res, 415, 'Content-Type must be image/jpeg');
      return;
    }
    let body;
    try {
      body = await readBody(req, MAX_EYE_BYTES);
    } catch (err) {
      sendStatus(res, err.status ?? 400, err.msg ?? 'Bad Request');
      if (err.status === 413) res.once('finish', () => req.destroy());
      return;
    }
    const qIdx = rawUrl.indexOf('?');
    const params = new URLSearchParams(qIdx >= 0 ? rawUrl.slice(qIdx + 1) : '');
    const tRaw = params.get('t');
    const runRaw = params.get('run');
    if (!INT_RE.test(tRaw ?? '') || !INT_RE.test(runRaw ?? '')) {
      sendStatus(res, 400, 't and run must be integers');
      return;
    }
    const t = Number(tRaw);
    const run = Number(runRaw);
    if (!Number.isSafeInteger(t) || !Number.isSafeInteger(run)) {
      sendStatus(res, 400, 't and run must be integers');
      return;
    }
    if (body.length < 2 || body[0] !== 0xff || body[1] !== 0xd8) {
      sendStatus(res, 400, 'Body must be JPEG');
      return;
    }
    if (params.get('boot') !== boot) {
      sendStatus(res, 409, 'This page is out of date. Reload it.');
      return;
    }
    if (run !== simulator.run) {
      sendStatus(res, 409, 'Stale run');
      return;
    }
    if (lastEyeRun === run && t <= lastEyeT) {
      sendStatus(res, 409, 'Stale timestamp');
      return;
    }
    const snap = findSnapshot(run, t);
    if (!snap) {
      sendStatus(res, 400, 'Unknown t');
      return;
    }
    lastEyeRun = run;
    lastEyeT = t;
    cameraLink.sendFrame(body, snap);
    res.writeHead(204);
    res.end();
  };

  const handleAction = async (req, res) => {
    const ct = (req.headers['content-type'] ?? '').split(';')[0].trim().toLowerCase();
    if (ct !== 'application/json') {
      sendStatus(res, 415, 'Content-Type must be application/json');
      return;
    }
    let body;
    try {
      body = await readJsonBody(req);
    } catch (err) {
      sendStatus(res, err.status ?? 400, err.msg ?? 'Bad Request');
      if (err.status === 413) res.once('finish', () => req.destroy());
      return;
    }
    const result = applyAction(body);
    if (typeof result === 'string') {
      sendStatus(res, 409, result);
      return;
    }
    if (!result) {
      sendStatus(res, 400, 'Invalid action');
      return;
    }
    res.writeHead(204);
    res.end();
  };

  const handleStatic = async (req, res) => {
    const filePath = resolveStaticPath(req.url ?? '/', publicDir, threeDir);
    if (!filePath) {
      sendStatus(res, 400, 'Bad path');
      return;
    }
    try {
      const stat = await fs.stat(filePath);
      if (!stat.isFile()) {
        sendStatus(res, 404, 'Not found');
        return;
      }
      const data = await fs.readFile(filePath);
      const mime = MIME_TYPES[path.extname(filePath).toLowerCase()] ?? 'application/octet-stream';
      res.writeHead(200, { 'content-type': mime, 'content-length': data.length });
      res.end(req.method === 'HEAD' ? undefined : data);
    } catch {
      sendStatus(res, 404, 'Not found');
    }
  };

  const httpServer = http.createServer((req, res) => {
    if (!isAllowedHost(req.headers.host)) {
      sendStatus(res, 403, 'Forbidden host');
      return;
    }
    const rawUrl = req.url ?? '/';
    const qIdx = rawUrl.indexOf('?');
    const pathname = qIdx >= 0 ? rawUrl.slice(0, qIdx) : rawUrl;

    if (req.method === 'GET' && pathname === '/events') {
      handleEvents(req, res);
    } else if (req.method === 'POST' && pathname === '/action') {
      handleAction(req, res);
    } else if (req.method === 'POST' && pathname === '/eye') {
      handleEye(req, res, rawUrl);
    } else if (req.method === 'GET' || req.method === 'HEAD') {
      handleStatic(req, res);
    } else {
      sendStatus(res, 405, 'Method not allowed');
    }
  });

  const tcpAddr = await listen(tcpServer, tcpPort, tcpHost);
  let cameraAddr;
  try {
    cameraAddr = await listen(cameraLink.server, cameraPort, tcpHost);
  } catch (err) {
    cameraLink.destroyAll();
    await closeServer(tcpServer);
    throw err;
  }
  let httpAddr;
  try {
    httpAddr = await listen(httpServer, httpPort, '127.0.0.1');
  } catch (err) {
    cameraLink.destroyAll();
    await Promise.all([closeServer(tcpServer), closeServer(cameraLink.server)]);
    throw err;
  }

  simulator.tcpPort = tcpAddr.port;

  let lastPerf = performance.now();
  const loopTimer = setInterval(() => {
    const now = performance.now();
    const dtMs = Math.min(Math.max(now - lastPerf, 0), MAX_CATCHUP_MS);
    lastPerf = now;
    const lines = simulator.step(dtMs);
    if (!currentSocket || !currentSocket.writable || currentSocket.destroyed) return;
    for (const line of lines) {
      if (currentSocket.writableLength > MAX_TCP_BACKLOG) break;
      currentSocket.write(line + '\r\n');
    }
  }, LOOP_INTERVAL_MS);

  const sseTimer = setInterval(() => {
    if (sseClients.size === 0) return;
    const payload = `data: ${JSON.stringify(recordSnapshot())}\n\n`;
    for (const res of sseClients) {
      if (res.destroyed || !res.writable) {
        sseClients.delete(res);
      } else if (res.writableLength <= MAX_SSE_BACKLOG) {
        res.write(payload);
      }
    }
  }, SSE_INTERVAL_MS);

  const close = async () => {
    if (closed) return;
    closed = true;
    clearInterval(loopTimer);
    clearInterval(sseTimer);
    for (const res of sseClients) res.end();
    sseClients.clear();
    currentSocket = null;
    for (const s of tcpSockets) s.destroy();
    tcpSockets.clear();
    cameraLink.destroyAll();
    httpServer.closeAllConnections?.();
    await Promise.all([closeServer(tcpServer), closeServer(cameraLink.server), closeServer(httpServer)]);
  };

  return {
    simulator,
    tcpPort: tcpAddr.port,
    cameraPort: cameraAddr.port,
    httpPort: httpAddr.port,
    close,
  };
}
