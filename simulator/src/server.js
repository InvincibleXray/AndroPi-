import fs from 'node:fs/promises';
import http from 'node:http';
import net from 'node:net';
import os from 'node:os';
import path from 'node:path';
import { performance } from 'node:perf_hooks';
import { fileURLToPath } from 'node:url';
import { Simulator } from './simulator.js';

const HERE = path.dirname(fileURLToPath(import.meta.url));
const DEFAULT_PUBLIC_DIR = path.resolve(HERE, '../public');
const DEFAULT_THREE_DIR = path.resolve(HERE, '../node_modules/three');

const LOOP_INTERVAL_MS = 10;
const SSE_INTERVAL_MS = 50;
const MAX_CATCHUP_MS = 250;
const MAX_ACTION_BYTES = 4096;
const MAX_TCP_BACKLOG = 64 * 1024;
const MAX_SSE_BACKLOG = 256 * 1024;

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

function readJsonBody(req) {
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
      if (size > MAX_ACTION_BYTES) {
        fail(413, 'Body too large');
        return;
      }
      chunks.push(chunk);
    });

    req.on('end', () => {
      if (done) return;
      done = true;
      try {
        resolve(JSON.parse(Buffer.concat(chunks).toString('utf8')));
      } catch {
        reject({ status: 400, msg: 'Invalid JSON' });
      }
    });

    req.on('error', () => fail(400, 'Read error'));
  });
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
  publicDir = DEFAULT_PUBLIC_DIR,
  threeDir = DEFAULT_THREE_DIR,
} = {}) {
  const simulator = new Simulator();
  simulator.addresses = getLanAddresses();

  const tcpSockets = new Set();
  const sseClients = new Set();
  let currentSocket = null;
  let closed = false;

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
        return true;
      case 'dropBox':
        return simulator.dropBox() || 'Saamne jagah nahi hai';
      case 'clearBoxes':
        simulator.clearBoxes();
        return true;
      case 'linkBlocked':
        if (typeof body.value !== 'boolean') return false;
        simulator.setLinkBlocked(body.value);
        if (body.value) dropCurrentSocket();
        return true;
      case 'fault':
        if (typeof body.id !== 'string' || !VALID_FAULTS.has(body.id)) return false;
        if (typeof body.value !== 'boolean') return false;
        return simulator.setFault(body.id, body.value);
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
    res.write(`data: ${JSON.stringify(simulator.snapshot())}\n\n`);
    sseClients.add(res);
    const cleanup = () => sseClients.delete(res);
    req.on('close', cleanup);
    res.on('error', cleanup);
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
    } else if (req.method === 'GET' || req.method === 'HEAD') {
      handleStatic(req, res);
    } else {
      sendStatus(res, 405, 'Method not allowed');
    }
  });

  const tcpAddr = await listen(tcpServer, tcpPort, tcpHost);
  let httpAddr;
  try {
    httpAddr = await listen(httpServer, httpPort, '127.0.0.1');
  } catch (err) {
    await closeServer(tcpServer);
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
    const payload = `data: ${JSON.stringify(simulator.snapshot())}\n\n`;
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
    httpServer.closeAllConnections?.();
    await Promise.all([closeServer(tcpServer), closeServer(httpServer)]);
  };

  return { simulator, tcpPort: tcpAddr.port, httpPort: httpAddr.port, close };
}
