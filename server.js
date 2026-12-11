#!/usr/bin/env node
// Venue server for Christmas Star Challenge. Zero dependencies (Node 18+).
//   node server.js            -> http://<this-pc>:8080  (wall screen)
//                                http://<this-pc>:8080/remote  (phone / iPad on the same Wi-Fi)
// It serves the game, relays operator commands between the remote and the wall
// (Server-Sent Events + POST), and stores uploaded prize images in ./uploads.
'use strict';
const http = require('http'), fs = require('fs'), path = require('path'), os = require('os'), crypto = require('crypto');

const PORT = Number(process.env.PORT) || 8080;
const ROOT = __dirname;
const GAME = path.join(ROOT, 'demo.html');
const UPLOADS = path.join(ROOT, 'uploads');
const MAX_UPLOAD = 12 * 1024 * 1024;
const EXT = { 'image/png': 'png', 'image/jpeg': 'jpg', 'image/webp': 'webp', 'image/gif': 'gif' };
const MIME = { png: 'image/png', jpg: 'image/jpeg', webp: 'image/webp', gif: 'image/gif', svg: 'image/svg+xml' };
fs.mkdirSync(UPLOADS, { recursive: true });

const clients = new Set();
let lastStatus = null;

function page() {
  // The game file is an HTML fragment (that is how it is published as an artifact); wrap it here.
  const body = fs.readFileSync(GAME, 'utf8');
  return '<!doctype html><html lang="en"><head><meta charset="utf-8">' +
    '<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">' +
    '<style>body{margin:0}[hidden]{display:none!important}</style>' +
    '<script>window.CSC_SERVER=true</script></head><body>' + body + '</body></html>';
}
function send(res, code, type, data) {
  res.writeHead(code, { 'content-type': type, 'cache-control': 'no-store' });
  res.end(data);
}
function readBody(req, limit) {
  return new Promise((resolve, reject) => {
    const chunks = []; let size = 0;
    req.on('data', c => { size += c.length; if (size > limit) { reject(new Error('too large')); req.destroy(); } else chunks.push(c); });
    req.on('end', () => resolve(Buffer.concat(chunks)));
    req.on('error', reject);
  });
}
function broadcast(msg) {
  const line = 'data: ' + JSON.stringify(msg) + '\n\n';
  for (const c of clients) c.write(line);
}

const server = http.createServer(async (req, res) => {
  const url = new URL(req.url, 'http://x');
  try {
    if (req.method === 'GET' && (url.pathname === '/' || url.pathname === '/index.html')) return send(res, 200, 'text/html; charset=utf-8', page());
    if (req.method === 'GET' && url.pathname === '/remote') { res.writeHead(302, { location: '/#remote' }); return res.end(); }

    if (req.method === 'GET' && url.pathname === '/api/events') {
      res.writeHead(200, { 'content-type': 'text/event-stream', 'cache-control': 'no-store', connection: 'keep-alive', 'x-accel-buffering': 'no' });
      res.write('retry: 1500\n\n');
      if (lastStatus) res.write('data: ' + JSON.stringify(lastStatus) + '\n\n');
      clients.add(res);
      req.on('close', () => clients.delete(res));
      return;
    }
    if (req.method === 'POST' && url.pathname === '/api/send') {
      const msg = JSON.parse((await readBody(req, 64 * 1024)).toString('utf8'));
      if (!msg || typeof msg.t !== 'string' || msg.t.length > 40) return send(res, 400, 'application/json', '{"error":"bad message"}');
      const out = { t: msg.t, d: msg.d };
      if (out.t === 'status') lastStatus = out;
      broadcast(out);
      return send(res, 200, 'application/json', '{"ok":true}');
    }
    if (req.method === 'POST' && url.pathname === '/api/upload') {
      const type = String(req.headers['content-type'] || '').split(';')[0].trim().toLowerCase();
      const ext = EXT[type];
      if (!ext) return send(res, 415, 'application/json', '{"error":"Use a PNG, JPG, WebP or GIF image"}');
      const buf = await readBody(req, MAX_UPLOAD);
      const name = 'prize-' + crypto.randomBytes(6).toString('hex') + '.' + ext;
      fs.writeFileSync(path.join(UPLOADS, name), buf);
      return send(res, 200, 'application/json', JSON.stringify({ name }));
    }
    if (req.method === 'GET' && url.pathname.startsWith('/uploads/')) {
      const name = path.basename(url.pathname);
      const file = path.join(UPLOADS, name);
      const ext = name.split('.').pop();
      if (!/^[A-Za-z0-9_.-]+$/.test(name) || !MIME[ext] || ext === 'svg' || !fs.existsSync(file)) return send(res, 404, 'text/plain', 'Not found');
      res.writeHead(200, { 'content-type': MIME[ext], 'cache-control': 'public, max-age=86400' });
      return fs.createReadStream(file).pipe(res);
    }
    send(res, 404, 'text/plain', 'Not found');
  } catch (e) {
    send(res, e.message === 'too large' ? 413 : 500, 'application/json', JSON.stringify({ error: e.message }));
  }
});

setInterval(() => { for (const c of clients) c.write(': ping\n\n'); }, 20000).unref();

server.listen(PORT, '0.0.0.0', () => {
  const ips = Object.values(os.networkInterfaces()).flat().filter(n => n && n.family === 'IPv4' && !n.internal).map(n => n.address);
  console.log('\nChristmas Star Challenge is running.\n');
  console.log('  Wall screen (this PC):   http://localhost:' + PORT);
  for (const ip of ips) console.log('  Phone / iPad remote:     http://' + ip + ':' + PORT + '/remote');
  console.log('\nKeep this window open. Phones must be on the same Wi-Fi as this PC.\n');
});
