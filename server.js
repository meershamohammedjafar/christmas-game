#!/usr/bin/env node
// Venue server for Christmas Star Challenge. Zero dependencies (Node 18+).
//   node server.js            -> http://<this-pc>:8080  (wall screen)
//                                http://<this-pc>:8080/remote  (phone / iPad on the same Wi-Fi)
// It serves the game, relays operator commands between the remote and the wall
// (Server-Sent Events + POST), and stores uploaded prize images in ./uploads.
//
// Ball sensor (Siminics PAVO LiDAR), off unless asked for:
//   node server.js --lidar [bindAddress]   listen for the sensor on UDP 2368 and turn ball
//                                          impacts into hits; http://<this-pc>:8080/sensor is
//                                          the technician page, /calibrate the wall page
//   node server.js --replay <file.pavo>    the same, fed from a recording
//   --lidar-port <n>, --lidar-data <dir>, --replay-once, --replay-as <sensor address>
//                                          see docs/SENSOR.md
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

// Added to the game page only when the sensor is on. The game itself (demo.html, in server
// mode) does the rest from the messages it receives: on "nav" it lays the set-up page over
// the game in a frame, without leaving the page, so the window keeps its size and its
// full-screen state; and it reports the size it is drawn at, because a calibration made at
// another size puts hits off target.
const WALL_SCRIPT = '<script>window.CSC_LIDAR=true</script>';

// Sound files the game asks for by a relative address (assets/win.mp3). Nothing else in
// that folder is served.
const ASSETS = path.join(ROOT, 'assets');
const SOUND = { mp3: 'audio/mpeg' };

function page(lidar) {
  // The game file is an HTML fragment (that is how it is published as an artifact); wrap it here.
  const body = fs.readFileSync(GAME, 'utf8');
  return '<!doctype html><html lang="en"><head><meta charset="utf-8">' +
    '<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">' +
    '<style>body{margin:0}[hidden]{display:none!important}</style>' +
    '<script>window.CSC_SERVER=true</script>' + (lidar ? WALL_SCRIPT : '') + '</head><body>' + body + '</body></html>';
}
function send(res, code, type, data) {
  res.writeHead(code, { 'content-type': type, 'cache-control': 'no-store' });
  res.end(data);
}
// A whole file, or the byte range the browser asks for (its audio player seeks with ranges).
function sendFile(req, res, file, type) {
  const size = fs.statSync(file).size;
  const head = { 'content-type': type, 'accept-ranges': 'bytes', 'cache-control': 'public, max-age=3600' };
  const m = /^bytes=(\d*)-(\d*)$/.exec(req.headers.range || '');
  if (m && (m[1] || m[2])) {
    const start = m[1] ? Number(m[1]) : Math.max(0, size - Number(m[2]));
    const end = m[1] && m[2] ? Math.min(Number(m[2]), size - 1) : size - 1;
    if (start > end || start >= size) { res.writeHead(416, { 'content-range': 'bytes */' + size }); return res.end(); }
    res.writeHead(206, Object.assign(head, { 'content-range': 'bytes ' + start + '-' + end + '/' + size, 'content-length': end - start + 1 }));
    return fs.createReadStream(file, { start, end }).pipe(res);
  }
  res.writeHead(200, Object.assign(head, { 'content-length': size }));
  fs.createReadStream(file).pipe(res);
}
function readBody(req, limit) {
  return new Promise((resolve, reject) => {
    const chunks = []; let size = 0;
    req.on('data', c => { size += c.length; if (size > limit) { reject(new Error('too large')); req.destroy(); } else chunks.push(c); });
    req.on('end', () => resolve(Buffer.concat(chunks)));
    req.on('error', reject);
  });
}

// Command line: --lidar [bindAddress] | --replay <file.pavo>, with --lidar-port <n>,
// --lidar-data <dir>, --replay-once and --replay-as <sensor address>. No sensor flag: no
// sensor, the server as it always was.
function parseArgs(argv) {
  const out = { lidar: null };
  let source = null, dataDir, port, replayAs;
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i], next = argv[i + 1];
    const value = next !== undefined && !next.startsWith('--') ? next : undefined;
    if (a === '--lidar') { source = { type: 'udp', address: value }; if (value !== undefined) i++; }
    else if (a === '--replay' && value !== undefined) { source = { type: 'replay', file: path.resolve(value) }; i++; }
    else if (a === '--replay-once') { if (source) source.loop = false; else out.once = true; }
    else if (a === '--replay-as' && value !== undefined) { replayAs = value; i++; }
    else if (a === '--lidar-port' && value !== undefined) { port = Number(value); i++; }
    else if (a === '--lidar-data' && value !== undefined) { dataDir = path.resolve(value); i++; }
  }
  if (source) {
    if (source.type === 'udp' && port) source.port = port;
    if (out.once) source.loop = false;
    // A recording is replayed under the address of the sensor it was made with, so the
    // calibration and the empty-wall measurement stored for that sensor apply to it.
    if (source.type === 'replay' && replayAs) source.id = replayAs;
    out.lidar = { source, dataDir };
  }
  return out;
}

// Starts the server. options: { port, host, lidar: { source, dataDir } | null, quiet }.
// Returns { server, bridge, close }.
function start(options) {
  const o = options || {};
  const clients = new Set();
  let lastStatus = null;

  function broadcast(msg, only) {
    const line = 'data: ' + JSON.stringify(msg) + '\n\n';
    // "only" names a stream a client must have asked for (?scan=1, ?live=1); the game page
    // never asks, so the high-rate sensor streams never reach it.
    for (const c of clients) if (!only || c[only]) c.write(line);
  }

  let bridge = null;
  if (o.lidar) {
    const { Bridge } = require('./lidar/bridge.js');
    bridge = new Bridge(o.lidar);
    // A "cmd" from the bridge is a ball the sensor saw on the wall. It is marked on the
    // envelope (the message itself stays {c:"hit",x,y}) so the game bursts the star at once
    // instead of first drawing a ball flying in; a relayed message can never carry the mark.
    bridge.on('msg', (t, d) => broadcast(t === 'cmd' ? { t, d, src: 'sensor' } : { t, d }, t === 'lidar.scan' ? 'wantScan' : t === 'lidar.live' ? 'wantLive' : null));
    bridge.start();
  }
  const sensorPage = (name) => {
    const file = path.join(ROOT, name);
    return fs.existsSync(file) ? fs.readFileSync(file, 'utf8') : null;
  };

  const server = http.createServer(async (req, res) => {
    const url = new URL(req.url, 'http://x');
    try {
      if (req.method === 'GET' && (url.pathname === '/' || url.pathname === '/index.html')) return send(res, 200, 'text/html; charset=utf-8', page(!!bridge));
      if (req.method === 'GET' && url.pathname === '/remote') { res.writeHead(302, { location: '/#remote' }); return res.end(); }

      if (req.method === 'GET' && url.pathname === '/api/events') {
        res.writeHead(200, { 'content-type': 'text/event-stream', 'cache-control': 'no-store', connection: 'keep-alive', 'x-accel-buffering': 'no' });
        res.write('retry: 1500\n\n');
        if (lastStatus) res.write('data: ' + JSON.stringify(lastStatus) + '\n\n');
        if (bridge) {
          // A page that has just loaded gets the sensor state at once, and is told which wall
          // page should be showing (a browser restarted mid-calibration finds its way back).
          res.wantScan = url.searchParams.get('scan') === '1';
          res.wantLive = url.searchParams.get('live') === '1';
          for (const m of [{ t: 'lidar', d: bridge.status() }, { t: 'lidar.cal', d: bridge.calState() }, { t: 'nav', d: { to: bridge.wallPage } }]) {
            res.write('data: ' + JSON.stringify(m) + '\n\n');
          }
        }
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
      if (req.method === 'GET' && url.pathname.startsWith('/assets/')) {
        // The name must be a plain file name with a sound extension: no folders, no "..".
        const name = url.pathname.slice('/assets/'.length);
        const type = SOUND[name.split('.').pop()];
        const file = path.join(ASSETS, name);
        if (!/^[A-Za-z0-9_-]+\.[a-z0-9]+$/.test(name) || !type || !fs.existsSync(file)) return send(res, 404, 'text/plain', 'Not found');
        return sendFile(req, res, file, type);
      }
      if (url.pathname === '/calibrate' || url.pathname === '/sensor' || url.pathname.startsWith('/api/lidar/')) {
        if (!bridge) return send(res, 404, 'text/plain', 'Not found: the ball sensor is off. Start the server with --lidar (or --replay <file.pavo>).');
        if (req.method === 'GET' && url.pathname === '/api/lidar/state') return send(res, 200, 'application/json', JSON.stringify(bridge.state()));
        if (req.method === 'POST' && url.pathname === '/api/lidar/cmd') {
          let cmd;
          try { cmd = JSON.parse((await readBody(req, 64 * 1024)).toString('utf8')); } catch (e) {
            return send(res, e.message === 'too large' ? 413 : 400, 'application/json', '{"ok":false,"error":"bad-json"}');
          }
          return send(res, 200, 'application/json', JSON.stringify(bridge.command(cmd)));
        }
        if (req.method === 'GET' && (url.pathname === '/calibrate' || url.pathname === '/sensor')) {
          const html = sensorPage(url.pathname.slice(1) + '.html');
          if (html === null) return send(res, 404, 'text/plain', url.pathname.slice(1) + '.html is missing from the server folder');
          return send(res, 200, 'text/html; charset=utf-8', html);
        }
      }
      send(res, 404, 'text/plain', 'Not found');
    } catch (e) {
      send(res, e.message === 'too large' ? 413 : 500, 'application/json', JSON.stringify({ error: e.message }));
    }
  });

  const ping = setInterval(() => { for (const c of clients) c.write(': ping\n\n'); }, 20000);
  ping.unref();

  const port = o.port === undefined ? PORT : o.port;
  server.listen(port, o.host || '0.0.0.0', () => {
    if (o.quiet) return;
    const shown = server.address().port;
    const ips = Object.values(os.networkInterfaces()).flat().filter(n => n && n.family === 'IPv4' && !n.internal).map(n => n.address);
    console.log('\nChristmas Star Challenge is running.\n');
    console.log('  Wall screen (this PC):   http://localhost:' + shown);
    for (const ip of ips) console.log('  Phone / iPad remote:     http://' + ip + ':' + shown + '/remote');
    if (bridge) {
      const src = bridge.source;
      console.log('\n  Ball sensor:             ' + (src.type === 'replay' ? 'replaying ' + src.file : 'listening on UDP ' + (src.address || '0.0.0.0') + ':' + src.port));
      for (const ip of ips) console.log('  Sensor page (technician): http://' + ip + ':' + shown + '/sensor');
      // The calibration holds for one window size only, so the wall browser must always open the same way.
      console.log('  Wall browser:            chrome --kiosk --autoplay-policy=no-user-gesture-required http://localhost:' + shown);
    }
    console.log('\nKeep this window open. Phones must be on the same Wi-Fi as this PC.\n');
  });

  return {
    server,
    bridge,
    close() {
      clearInterval(ping);
      if (bridge) bridge.stop();
      for (const c of clients) c.destroy();
      return new Promise((resolve) => server.close(resolve));
    },
  };
}

if (require.main === module) start(parseArgs(process.argv.slice(2)));

module.exports = { start, parseArgs };
