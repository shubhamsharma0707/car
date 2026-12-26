import { createReadStream } from 'node:fs';
import { stat } from 'node:fs/promises';
import { createServer } from 'node:http';
import { extname, join, resolve } from 'node:path';

const ROOT_DIR = resolve(import.meta.dirname, '..');
const VIEWER_DIR = join(ROOT_DIR, 'viewer');
const DIST_DIR = join(ROOT_DIR, 'dist');
const CONFIG_DIR = join(ROOT_DIR, 'config');
const PORT = Number(process.env.PORT ?? 4300);

const MIME = {
  '.html': 'text/html; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.js': 'application/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.svg': 'image/svg+xml',
};

function resolveFile(reqPath) {
  if (reqPath === '/') return { base: VIEWER_DIR, full: join(VIEWER_DIR, 'index.html') };
  if (reqPath.startsWith('/dist/')) {
    return { base: DIST_DIR, full: join(DIST_DIR, reqPath.slice('/dist/'.length)) };
  }
  if (reqPath.startsWith('/config/')) {
    return { base: CONFIG_DIR, full: join(CONFIG_DIR, reqPath.slice('/config/'.length)) };
  }
  return { base: VIEWER_DIR, full: join(VIEWER_DIR, reqPath.replace(/^\/+/, '')) };
}

const server = createServer(async (req, res) => {
  const reqPath = (req.url ?? '/').split('?')[0];
  const { base, full } = resolveFile(reqPath);
  if (!full.startsWith(base)) {
    res.writeHead(403).end('Forbidden');
    return;
  }
  try {
    const info = await stat(full);
    if (!info.isFile()) {
      res.writeHead(404).end('Not found');
      return;
    }
    res.writeHead(200, { 'Content-Type': MIME[extname(full)] ?? 'application/octet-stream' });
    createReadStream(full).pipe(res);
  } catch {
    res.writeHead(404).end('Not found');
  }
});

function listenWithFallback(port, remainingRetries = 10) {
  server.once('error', (err) => {
    if (err.code === 'EADDRINUSE' && remainingRetries > 0) {
      console.log(`Port ${port} is already in use, trying ${port + 1}...`);
      listenWithFallback(port + 1, remainingRetries - 1);
      return;
    }
    throw err;
  });
  server.listen(port, '127.0.0.1', () => {
    console.log(`Car physics 3D debug viewer running at http://127.0.0.1:${port}`);
  });
}

listenWithFallback(PORT);
