import assert from 'node:assert/strict';
import { execFile } from 'node:child_process';
import { promisify } from 'node:util';
import test from 'node:test';
import { createServer } from 'vite';

// Separate from the dependency-free unit suite: requires Chromium on PATH
// (or CHROMIUM_BIN). Vite compiles the real Svelte component and stores.
test('drone Explore here in a browser', { timeout: 60_000 }, async (t) => {
  const server = await createServer({
    server: { port: 0, open: false },
    plugins: [{
      name: 'explore-here-fixture',
      configureServer(server) {
        server.middlewares.use('/__explore_here', (_req, res) => {
          res.setHeader('Content-Type', 'text/html');
          res.end('<html><body><main></main><pre id="results">pending</pre>' +
            '<script type="module" src="/tests/fixtures/droneFlightPanel.browser.ts"></script></body></html>');
        });
      }
    }]
  });
  await server.listen();
  try {
    const url = new URL('/__explore_here', server.resolvedUrls!.local[0]).href;
    const { stdout } = await promisify(execFile)(process.env.CHROMIUM_BIN ?? 'chromium', [
      '--headless', '--no-sandbox', '--disable-gpu', '--no-first-run',
      '--virtual-time-budget=15000', '--dump-dom', url
    ], { timeout: 55_000, maxBuffer: 2_000_000 });
    const encoded = stdout.match(/<pre id="results">([^<]+)<\/pre>/)?.[1];
    assert.ok(encoded && encoded !== 'pending', 'browser fixture must complete');
    const results = JSON.parse(decodeURIComponent(encoded)) as { name: string; error?: string }[];
    assert.ok(results.length > 0);
    for (const result of results) {
      await t.test(result.name, () => assert.equal(result.error, undefined));
    }
  } finally {
    await server.close();
  }
});
