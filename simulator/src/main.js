import { getLanAddresses, startServer } from './server.js';

try {
  const server = await startServer({ tcpHost: process.env.SIM_HOST || '0.0.0.0' });
  const ips = getLanAddresses();
  console.log('Simulator is running.');
  console.log(
    ips.length > 0
      ? `Enter this IP in the phone app: ${ips.join(', ')}`
      : 'No LAN address found. Connect this PC to Wi-Fi, then enter its IP in the phone app.',
  );
  console.log(`Port: ${server.tcpPort}`);
  console.log(`Camera port: ${server.cameraPort}`);
  console.log(`Open this page in the browser: http://127.0.0.1:${server.httpPort}`);
  console.log('Press Ctrl+C to stop.');

  const shutdown = async () => {
    await server.close();
    process.exit(0);
  };
  process.once('SIGINT', shutdown);
  process.once('SIGTERM', shutdown);
} catch (err) {
  if (err?.code === 'EADDRINUSE') {
    console.error(`Error: port ${err.port ?? 'unknown'} is already in use (is the simulator already running?).`);
    process.exit(1);
  }
  console.error(err);
  process.exit(1);
}
