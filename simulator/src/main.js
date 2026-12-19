import { getLanAddresses, startServer } from './server.js';

try {
  const server = await startServer({ tcpHost: process.env.SIM_HOST || '0.0.0.0' });
  const ips = getLanAddresses();
  console.log('Simulator chal gaya!');
  console.log(
    ips.length > 0
      ? `Phone app mein ye IP daalo: ${ips.join(', ')}`
      : 'Phone app mein apne PC ka LAN IP daalo (abhi koi non-internal IPv4 nahi mila).',
  );
  console.log(`Port: ${server.tcpPort}`);
  console.log(`Browser mein ye page kholo: http://127.0.0.1:${server.httpPort}`);
  console.log('Band karne ke liye Ctrl+C dabao.');

  const shutdown = async () => {
    await server.close();
    process.exit(0);
  };
  process.once('SIGINT', shutdown);
  process.once('SIGTERM', shutdown);
} catch (err) {
  if (err?.code === 'EADDRINUSE') {
    console.error(`Error: Port ${err.port ?? 'unknown'} pehle se use mein hai (EADDRINUSE).`);
    process.exit(1);
  }
  console.error(err);
  process.exit(1);
}
