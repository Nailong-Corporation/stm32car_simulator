import { createServer } from 'vite';

// Use the project's TypeScript transform; keep the cache inside this staged copy.
const server = await createServer({
  server: { middlewareMode: true },
  logLevel: 'error',
  cacheDir: '.vite-test-cache',
  optimizeDeps: { noDiscovery: true, include: [] },
  resolve: { preserveSymlinks: true },
});

try {
  await server.ssrLoadModule('/tests/physics.test.ts');
  await server.ssrLoadModule('/tests/startup.test.ts');
  await server.ssrLoadModule('/tests/firmware_sync.test.ts');
  await server.ssrLoadModule('/tests/interference_and_track.test.ts');
  if (!process.argv.includes('--contract-only') && !process.argv.includes('--physics-only')) {
    await server.ssrLoadModule('/tests/full_lap.test.ts');
    await server.ssrLoadModule('/tests/finals_2026.test.ts');
  }
} finally {
  await server.close();
}
