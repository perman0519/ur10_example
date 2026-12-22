import { existsSync, readFileSync, statSync } from 'node:fs';
import { createServer } from 'node:http';
import { extname, join, normalize } from 'node:path';
import { fileURLToPath } from 'node:url';
import { gzipSync } from 'node:zlib';

const base = '/ur10_example/';
const root = fileURLToPath(new URL('../../dist/', import.meta.url));
const types = { '.html': 'text/html; charset=utf-8', '.js': 'text/javascript', '.css': 'text/css', '.wasm': 'application/wasm', '.txt': 'text/plain' };
const zipped = new Map();

function zip(file) {
  const { mtimeMs } = statSync(file);
  if (zipped.get(file)?.mtimeMs !== mtimeMs) zipped.set(file, { mtimeMs, body: gzipSync(readFileSync(file), { level: 1 }) });
  return zipped.get(file).body;
}

createServer((request, response) => {
  const path = new URL(request.url, 'http://localhost').pathname;
  const file = path.startsWith(base) ? join(root, normalize(path.slice(base.length) || 'index.html')) : '';
  if (!file.startsWith(root) || !existsSync(file) || !statSync(file).isFile()) {
    response.writeHead(404).end('not found');
    return;
  }
  const body = zip(file);
  response.writeHead(200, {
    'content-type': types[extname(file)] ?? 'application/octet-stream', 'content-encoding': 'gzip', 'content-length': body.length, 'cache-control': 'max-age=600',
  });
  response.end(body);
}).listen(Number(process.env.PORT ?? 4175), '127.0.0.1');
