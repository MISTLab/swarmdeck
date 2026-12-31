import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { mkdtemp, rm } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { basename, dirname, join, resolve } from 'node:path';
import test from 'node:test';
import { createServer } from 'vite';

// Opt-in: point this at the loopback port of a four-robot ARGoS demo.
// The fixture uses only the same-origin HLS GET proxy on that port.
const port = process.env.SWARMDECK_CAMERA_TEST_PORT;
test('camera decodes frames for all four robots when ICE is unreachable', {
  skip: !port, timeout: 240_000
}, async (t) => {
  assert.match(port!, /^\d{1,5}$/);
  const result = Promise.withResolvers<void>();
  const server = await createServer({
    server: {
      host: '127.0.0.1', port: 0, open: false,
      proxy: {
        '/hls': {
          target: 'http://127.0.0.1:' + port,
          rewrite: (path) => path,
          configure: () => {}
        }
      }
    },
    plugins: [{
      name: 'video-fixture',
      configureServer(server) {
        server.middlewares.use('/__camera', (_req, res) => {
          res.setHeader('Content-Type', 'text/html');
          res.end('<html><body><main></main>' +
            '<script type="module" src="/tests/fixtures/cameraPanel.browser.ts"></script></body></html>');
        });
        let received = 0;
        server.middlewares.use('/__observations', async (req, res) => {
          let body = '';
          for await (const chunk of req) body += chunk;
          res.end();
          try {
            const sample = JSON.parse(body);
            if (sample.error) throw new Error(sample.error);
            t.diagnostic(JSON.stringify(sample));
            assert.equal(sample.id, 'robot_' + received);
            assert.equal(sample.peerAttempts, 0, 'the tunnel must start with the HTTP path');
            assert.ok(sample.width > 0 && sample.frames >= 3);
            if (++received === 4) result.resolve();
          } catch (error) { result.reject(error); }
        });
      }
    }]
  });
  const profile = await mkdtemp(join(tmpdir(), 'swarmdeck-camera-'));
  try {
    await server.listen();
    const url = new URL('/__camera', server.resolvedUrls!.local[0]).href;
    const browser = spawn(process.env.CHROMIUM_BIN ?? 'chromium', [
      '--headless', '--no-first-run', '--disable-gpu', '--user-data-dir=' + profile, url
    ], { windowsHide: true, stdio: 'ignore' });
    browser.on('error', result.reject);
    browser.on('exit', () => result.reject(new Error('Browser exited before the test completed')));
    const timer = setTimeout(() => result.reject(new Error('Camera test timed out')), 225_000);
    try {
      await result.promise;
    } finally {
      clearTimeout(timer);
      browser.kill();
    }
  } finally {
    await server.close();
    assert.equal(dirname(resolve(profile)), resolve(tmpdir()));
    assert.match(basename(profile), /^swarmdeck-camera-[a-zA-Z0-9]+$/);
    await rm(profile, { recursive: true, force: true, maxRetries: 5 });
  }
});
