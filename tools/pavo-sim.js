#!/usr/bin/env node
'use strict';
// PAVO sensor simulator, command line. It sends the UDP packets a real sensor would send, in
// real time, from a virtual wall with balls, hands and passers-by (see lidar/sim.js for what
// is modelled and what is assumed). Use it to run the bridge and the wall pages without
// hardware:
//
//   node tools/pavo-sim.js                          empty scene to 127.0.0.1:2368
//   node tools/pavo-sim.js --scenario throws        random throws
//   node tools/pavo-sim.js --scenario follow        follow the server's calibration prompts
//   node tools/pavo-sim.js --fast --seconds 20 --record out.pavo --scenario throws
//                                                   write a recording, no network, no waiting
//
// While it runs, a small HTTP port (default http://127.0.0.1:8377) takes commands, so tests
// and scripts can throw a ball at a chosen point and read back the ground truth.
// `--help` lists everything.

const dgram = require('dgram');
const http = require('http');
const fs = require('fs');
const path = require('path');

const pavo = require('../lidar/pavo.js');
const { Simulator, makeRandom } = require('../lidar/sim.js');

const HELP = `PAVO sensor simulator

Output
  --to host[:port]      where the packets go (default 127.0.0.1:2368)
  --bind address        source address; the bridge tells sensors apart by it (e.g. 127.0.0.2 for
                        a second instance, which is a separate world with its own balls)
  --source-port n       source port (default: any free port; the real sensor uses 2368)
  --record file.pavo    also write the packets to a recording
  --fast                no network and no waiting: run the virtual clock for --seconds, then exit
  --seconds n           stop after n seconds
  --loss p              chance that a packet is lost on the way (0..1)
  --control port        HTTP control port (default 8377; 0 = any free port, off = none)
  --control-host addr   address of the control port (default 127.0.0.1)
  --truth file.jsonl    append one line of ground truth per throw
  --quiet               print nothing but errors

World
  --world stage|top10x4 stage (default): the venue, a 5 m x 2 m wall 0.4 m above a stage floor,
                        sensor under the bottom edge at the centre looking up, loudspeakers at
                        the side edges, a dark canopy along the top. top10x4: the first
                        assumption, 10 m x 4 m with the sensor above the top edge, for comparison
  --seed n              same seed, same run (default 1)
  --offset m            scan plane distance from the wall (default 0.10)
  --pitch deg, --roll deg   plane tilt (plane leaves the wall towards the bottom / the right)
  --yaw deg, --mirror   sensor rotation in the plane; sensor mounted the other way round
  --sensor-x m          sensor position from the left edge (default: centre)
  --sensor-below m      stage: metres below the bottom edge (default 0.18)
  --sensor-above m      top10x4: metres above the top edge (default 0.25)
  --width m, --height m wall size (default 5 x 2; the stage stays 2000 x 800 px)
  --canopy r            stage: reflectivity of the canopy, 0 = it returns nothing (default 0.04)
  --model 10H|20H|30H   range class of the sensor (default 10H)
  --merge 1|2           2 = 0.48 deg per point (default), 1 = 0.24 deg
  --beam ideal|normal|pessimistic   how a beam that is partly on an object behaves
  --no-noise, --no-shake
  --background stage|mall|open|none
  --floor-gap m         floor below the wall's bottom edge (default 0.40)
  --walkers n           people per minute walking through the plane beyond the wall edges
  --spikes n            stray single short readings per second

Scenarios (--scenario a,b,...)
  empty     nothing moves (default)
  throws    random throws: --rate per second (0.5), --count n, --speed 5-12, --diameter 0.15,
            --incidence 0-40
  grid      throws at a fixed 5 x 3 grid of points, one every 1/rate seconds
  hold      a probe held at --at u,v for --hold seconds (default: until released);
            --probe ball|cylinder|fist|hand
  rest      a ball lying on the floor against the wall at --at u
  follow    follow the calibration prompts of the server at --server (default
            http://localhost:8080): hold the probe on each target the wall shows

Control port (JSON; POST a body or GET with a query string)
  GET  /state      set-up and counters          GET  /truth      ground truth so far
  POST /throw      {u, v, speed, diameter, angleH, angleV, restitution, contact, delay}
                   or {random: true, count, speed: [lo, hi], ...}
  POST /hold       {u, v, probe, diameter, seconds, aimSd, tremor, from}  ->  {id}
  POST /release    {id}  (no id: every held probe)
  POST /rest       {u, diameter, seconds}       POST /walker     {x, z, vx, vz, seconds}
  POST /clear      {kind}                       POST /pause      {seconds}   POST /resume
  POST /follow     {on, server}                 POST /stop
`;

const NUMBERS = ['source-port', 'seconds', 'loss', 'seed', 'offset', 'pitch', 'roll', 'yaw', 'sensor-x', 'sensor-above',
  'sensor-below', 'width', 'height', 'canopy', 'merge', 'floor-gap', 'walkers', 'spikes', 'rate', 'count', 'hold', 'aim-sd', 'reaction'];
const FLAGS = ['fast', 'quiet', 'mirror', 'no-noise', 'no-shake', 'help'];

// "--name value" pairs and bare flags into an object. Unknown options are an error: a typo
// should not silently run the default.
function parseArgs(argv) {
  const known = new Set(NUMBERS.concat(FLAGS, ['to', 'bind', 'record', 'control', 'control-host', 'truth', 'model', 'beam', 'background', 'world',
    'scenario', 'speed', 'diameter', 'incidence', 'at', 'probe', 'server']));
  const out = {};
  for (let i = 0; i < argv.length; i++) {
    const arg = argv[i];
    if (!arg.startsWith('--')) throw new Error('unexpected argument: ' + arg);
    const name = arg.slice(2);
    if (!known.has(name)) throw new Error('unknown option: ' + arg + ' (see --help)');
    if (FLAGS.includes(name)) { out[name] = true; continue; }
    const value = argv[++i];
    if (value === undefined) throw new Error(arg + ' needs a value');
    if (NUMBERS.includes(name)) {
      out[name] = Number(value);
      if (!Number.isFinite(out[name])) throw new Error(arg + ' needs a number, got ' + value);
    } else out[name] = value;
  }
  return out;
}

// "8" -> 8, "5-12" -> [5, 12]
function range(text, fallback) {
  if (text === undefined) return fallback;
  if (typeof text !== 'string') return text;
  const parts = text.split('-').map(Number);
  if (parts.some((n) => !Number.isFinite(n)) || parts.length > 2) throw new Error('not a number or a range: ' + text);
  return parts.length === 2 ? parts : parts[0];
}

function simOptions(a) {
  const o = { seed: a.seed === undefined ? 1 : a.seed, wall: {}, plane: {}, sensor: {}, scanner: {} };
  if (a.world !== undefined) o.world = a.world;
  if (a.width !== undefined) o.wall.width = a.width;
  if (a.height !== undefined) o.wall.height = a.height;
  if (a['sensor-below'] !== undefined) o.sensor.below = a['sensor-below'];
  if (a.canopy !== undefined) o.venue = { canopy: a.canopy };
  if (a.offset !== undefined) o.plane.offset = a.offset;
  if (a.pitch !== undefined) o.plane.pitchDeg = a.pitch;
  if (a.roll !== undefined) o.plane.rollDeg = a.roll;
  if (a.yaw !== undefined) o.sensor.yawDeg = a.yaw;
  if (a.mirror) o.sensor.mirror = true;
  if (a['sensor-x'] !== undefined) o.sensor.x = a['sensor-x'];
  if (a['sensor-above'] !== undefined) o.sensor.above = a['sensor-above'];
  if (a.model !== undefined) o.sensor.model = a.model;
  if (a.merge !== undefined) o.scanner.pointsPerRev = a.merge === 1 ? 1500 : 750;
  if (a.beam !== undefined) o.beam = a.beam;
  if (a['no-noise']) o.noise = false;
  if (a['no-shake']) o.shake = false;
  if (a.background !== undefined) o.background = a.background;
  if (a['floor-gap'] !== undefined) o.wall.bottomAboveFloor = a['floor-gap'];
  if (a.walkers !== undefined) o.crowd = a.walkers;
  if (a.spikes !== undefined) o.noise = Object.assign({}, o.noise || {}, { spikes: a.spikes });
  return o;
}

// ---------------------------------------------------------------------------------------
// THE ONE PLACE THAT KNOWS WHAT THE SERVER'S CALIBRATION MESSAGES LOOK LIKE.
//
// The server announces calibration progress on its event stream as {t: "lidar.cal", d: {...}}.
// When this was written the exact shape of d was not fixed, so this function accepts the
// likely spellings and nothing else in the simulator looks inside the message. If the
// follower does not react to the wall's prompts, this is the function to adjust.
//
// It answers one question: is the technician being asked to touch a target right now, and
// where? Returns null for any other message, or
//   { touch: false }                 a calibration message, but nothing to touch at the moment
//   { touch: true, key, u, v, probe, diameter }
//                                    touch the wall at u, v (0..1); key names the target
//
// Understood:
//   d.active === false: no session, nothing to touch.
//   the phase, as d.phase, d.state, d.step or d.stage: a string. Touch when it says a target is
//     waiting or being held ("target", "touch", "hold", "dwell", "point", "waiting"); do not
//     touch when it says to take the probe away or anything else ("lift", "clear", "remove",
//     "release", "captured", "background", "review", "done", "idle").
//   the target, as d.target, or d.targets[d.index] (also d.current or d.i as the index).
//     Its position is read from x, y, else u, v, else px, py. A pair within 0..1 is a
//     fraction of the wall; anything larger is stage pixels (2000 x 800).
//   d.probe = { type, diameter }: what the server expects to be held, passed on as a hint.
// The bridge as it stood when this was written sends
//   { active, phase: 'clear' | 'background' | 'target' | 'lift' | 'review', index,
//     targets: [{ index, u, v (stage pixels), x, y (0..1), state }], probe: { type, diameter } }.
const STAGE_W = 2000, STAGE_H = 800;

function calibrationPrompt(msg) {
  if (!msg || msg.t !== 'lidar.cal' || !msg.d || typeof msg.d !== 'object') return null;
  const d = msg.d;
  if (d.active === false) return { touch: false };
  let phase = '';
  for (const key of ['phase', 'state', 'step', 'stage']) {
    if (typeof d[key] === 'string') { phase = d[key].toLowerCase(); break; }
  }
  const index = [d.index, d.current, d.i].find((v) => Number.isInteger(v));
  let target = d.target && typeof d.target === 'object' ? d.target : null;
  if (!target && Array.isArray(d.targets) && index !== undefined) target = d.targets[index] || null;
  if (!target) return { touch: false };
  if (/lift|clear|remove|leave|release|away|captur|confirm|done|accept|background|review|idle|cancel|fit/.test(phase)) return { touch: false };
  if (phase && !/target|touch|hold|dwell|point|wait|press|collect|prompt/.test(phase)) return { touch: false };

  let u, v;
  for (const [a, b] of [['x', 'y'], ['u', 'v'], ['px', 'py']]) {
    if (!Number.isFinite(target[a]) || !Number.isFinite(target[b])) continue;
    const fractions = target[a] <= 1 && target[b] <= 1;
    u = fractions ? target[a] : target[a] / STAGE_W;
    v = fractions ? target[b] : target[b] / STAGE_H;
    break;
  }
  if (!(u >= 0 && u <= 1 && v >= 0 && v <= 1)) return { touch: false };
  const id = target.id !== undefined ? target.id : index;
  const probe = d.probe && typeof d.probe === 'object' ? d.probe : null;
  return {
    touch: true, key: (id !== undefined ? id + ':' : '') + u.toFixed(4) + ',' + v.toFixed(4), u, v,
    probe: probe && typeof probe.type === 'string' ? probe.type : null,
    diameter: probe && Number.isFinite(probe.diameter) ? probe.diameter : null,
  };
}

// ---------------------------------------------------------------------------------------

class Runner {
  constructor(args) {
    this.args = args;
    this.sim = new Simulator(simOptions(args));
    this.quiet = !!args.quiet;
    this.fast = !!args.fast;
    this.events = [];           // things to do at a virtual time: [{ t, fn }], soonest first
    this.sent = 0;
    this.lost = 0;
    this.pausedUntil = -1;      // virtual time; Infinity = until /resume
    this.epoch = null;          // wall-clock milliseconds of virtual time 0
    this.pending = [];          // throws whose outcome is not logged yet
    this.follower = null;
    this._rnd = makeRandom((args.seed || 1) * 31 + 5);
    this._recorder = args.record ? new pavo.Recorder(args.record) : null;
    this._truthFile = args.truth || null;
    this._stopped = false;
  }

  log(text) { if (!this.quiet) console.log(text); }

  // Do something when the virtual clock reaches t.
  at(t, fn) {
    let i = this.events.length;
    while (i > 0 && this.events[i - 1].t > t) i--;
    this.events.splice(i, 0, { t, fn });
  }

  // ----- commands (used by scenarios and by the control port)

  throwBall(o) {
    o = o || {};
    const sim = this.sim;
    const count = o.random ? (o.count || 1) : 1;
    const made = [];
    for (let i = 0; i < count; i++) {
      const at = sim.time + (o.delay === undefined ? 0.3 : o.delay) + i * (o.every === undefined ? 0.5 : o.every);
      const spec = Object.assign({}, o, { at });
      const truth = o.random || o.u === undefined && o.x === undefined ? sim.throwRandom(spec) : sim.throwBall(spec);
      this.pending.push(truth);
      made.push(truth);
    }
    return made;
  }

  // Report throws once the ball has had time to come and go.
  _settle() {
    while (this.pending.length && this.sim.time > this.pending[0].tContact + 0.6) {
      const t = this.pending.shift();
      const sight = t.sightings.filter((s) => s.points > 0 && s.tFirst < t.tContact + 0.5);
      const points = sight.reduce((n, s) => n + s.points, 0);
      this.log('throw #' + t.id + '  u=' + t.u.toFixed(3) + ' v=' + t.v.toFixed(3) + '  ' + (t.diameter * 100).toFixed(0) + ' cm at ' +
        t.speed.toFixed(1) + ' m/s  in plane ' + (t.dwell * 1000).toFixed(0) + ' ms: ' +
        (sight.length ? 'seen in ' + sight.length + ' scan' + (sight.length > 1 ? 's' : '') + ', ' + points + ' point' + (points > 1 ? 's' : '') : 'NOT SEEN by the beam'));
      if (this._truthFile) {
        const line = Object.assign({}, t, { contactEpoch: this.epoch === null ? null : this.epoch + t.tContact * 1000 });
        line.sightings = t.sightings.map((s) => ({ rev: s.rev, points: s.points, mixed: s.mixed, tFirst: s.tFirst, tLast: s.tLast, u: s.u, v: s.v }));
        fs.appendFileSync(this._truthFile, JSON.stringify(line) + '\n');
      }
    }
  }

  state() {
    return {
      sim: this.sim.describe(),
      epoch: this.epoch,
      sent: this.sent, lost: this.lost,
      paused: this.sim.time < this.pausedUntil,
      following: this.follower ? this.follower.status() : null,
      to: this.fast ? null : this.host + ':' + this.port,
    };
  }

  // ----- scenarios

  scenario(name) {
    const a = this.args, sim = this.sim;
    const rate = a.rate === undefined ? 0.5 : a.rate;
    const throwSpec = { speed: range(a.speed, [5, 12]), diameter: range(a.diameter, 0.15), incidence: range(a.incidence, [0, 40]) };
    if (name === 'empty') return;
    if (name === 'throws') {
      let left = a.count === undefined ? Infinity : a.count;
      const next = (t) => this.at(t, () => {
        if (left-- <= 0) return;
        this.throwBall(Object.assign({ random: true }, throwSpec));
        next(sim.time - Math.log(1 - this._rnd()) / rate);     // random gaps, `rate` per second on average
      });
      next(1);
    } else if (name === 'grid') {
      const points = [];
      for (const v of [0.2, 0.5, 0.8]) for (const u of [0.1, 0.3, 0.5, 0.7, 0.9]) points.push([u, v]);
      let i = 0, left = a.count === undefined ? Infinity : a.count;
      const next = (t) => this.at(t, () => {
        if (left-- <= 0) return;
        const p = points[i++ % points.length];
        this.throwBall(Object.assign({}, throwSpec, { u: p[0], v: p[1], speed: pickMid(throwSpec.speed), diameter: pickMid(throwSpec.diameter) }));
        next(sim.time + 1 / rate);
      });
      next(1);
    } else if (name === 'hold') {
      const uv = (a.at || '0.5,0.5').split(',').map(Number);
      this.at(1, () => sim.hold({ u: uv[0], v: uv[1], probe: a.probe, diameter: pickMid(throwSpec.diameter), seconds: a.hold, aimSd: a['aim-sd'] }));
    } else if (name === 'rest') {
      const u = Number((a.at || '0.5').split(',')[0]);
      this.at(1, () => sim.restBall({ u, diameter: pickMid(throwSpec.diameter) }));
    } else if (name === 'follow') {
      if (this.fast) throw new Error('the follow scenario needs the real-time mode (no --fast)');
      this.follow(true, a.server);
    } else {
      throw new Error('unknown scenario: ' + name + ' (see --help)');
    }
  }

  follow(on, server) {
    if (this.follower) { this.follower.stop(); this.follower = null; }
    if (on) {
      this.follower = new Follower(this, server || 'http://localhost:8080');
      this.follower.start();
    }
  }

  // ----- the clock

  // Everything due up to virtual time `until`: scheduled events and packets.
  advance(until) {
    const sim = this.sim;
    for (;;) {
      const due = sim.nextPacketTime();
      if (due > until) break;
      while (this.events.length && this.events[0].t <= due) this.events.shift().fn();
      const p = sim.nextPacket();
      this._emit(p.buf, p.t);
    }
    this._settle();
  }

  _emit(buf, t) {
    if (t < this.pausedUntil) return;                   // "unplugged": the sensor sends nothing
    if (this.args.loss > 0 && this._rnd() < this.args.loss) { this.lost++; return; }
    if (this._recorder) this._recorder.write(buf, t);
    if (this.socket) this.socket.send(buf, this.port, this.host);
    this.sent++;
  }

  runFast(seconds) {
    this.advance(seconds);
    this.stop();
  }

  runRealTime() {
    const a = this.args;
    const to = String(a.to || '127.0.0.1').split(':');
    this.host = to[0];
    this.port = to[1] ? Number(to[1]) : pavo.PORT;
    this.socket = dgram.createSocket('udp4');
    this.socket.on('error', (e) => { if (!this.quiet) console.error('UDP: ' + e.message); });
    return new Promise((resolve) => {
      this._done = resolve;
      this.socket.bind(a['source-port'] || 0, a.bind, () => {
        const start = pavo.monotonic();
        this.epoch = Date.now();
        let lastReport = 0, lastSent = 0;
        const tick = () => {
          if (this._stopped) return;
          let now = pavo.monotonic() - start;
          if (now - this.sim.nextPacketTime() > 1) {
            // The process was held up (a sleeping laptop, a debugger). Do not send a second's
            // worth of packets in one burst; move on and count them as lost.
            const skipTo = now - 0.05, socket = this.socket, recorder = this._recorder;
            const before = this.sent;
            this.socket = null; this._recorder = null;
            this.advance(skipTo);
            this.lost += this.sent - before; this.sent = before;
            this.socket = socket; this._recorder = recorder;
            now = pavo.monotonic() - start;
          }
          this.advance(now);
          if (now - lastReport >= 5) {
            this.log('t=' + now.toFixed(0) + ' s  ' + ((this.sent - lastSent) / (now - lastReport)).toFixed(0) + ' packets/s to ' + this.host + ':' + this.port);
            lastReport = now; lastSent = this.sent;
          }
          if (a.seconds !== undefined && now >= a.seconds) return this.stop();
          this._timer = setTimeout(tick, 1);
        };
        tick();
      });
    });
  }

  stop() {
    if (this._stopped) return;
    this._stopped = true;
    clearTimeout(this._timer);
    this._settle();
    if (this.follower) this.follower.stop();
    if (this._recorder) this._recorder.close();
    if (this.socket) this.socket.close();
    if (this.control) {
      this.control.close();
      // Idle keep-alive connections would keep the process alive (Node 18.2 and later can drop them).
      if (this.control.closeAllConnections) this.control.closeAllConnections();
    }
    if (this._done) this._done();
  }

  // ----- HTTP control port

  startControl(port, host) {
    const routes = {
      'GET /state': () => this.state(),
      'GET /truth': () => this.sim.exportTruth(this.epoch === null ? undefined : this.epoch),
      'POST /throw': (b) => ({ throws: this.throwBall(b).map((t) => ({ id: t.id, u: t.u, v: t.v, tContact: t.tContact, contactEpoch: this.epoch === null ? null : this.epoch + t.tContact * 1000 })) }),
      'POST /hold': (b) => { const t = this.sim.hold(b); return { id: t.id, actual: t.actual }; },
      'POST /release': (b) => ({ released: this.sim.release(b.id) }),
      'POST /rest': (b) => ({ id: this.sim.restBall(b).id }),
      'POST /walker': (b) => ({ id: this.sim.walker(b).id }),
      'POST /clear': (b) => { this.sim.clear(b.kind); return {}; },
      'POST /pause': (b) => { this.pausedUntil = b.seconds === undefined ? Infinity : this.sim.time + b.seconds; return {}; },
      'POST /resume': () => { this.pausedUntil = -1; return {}; },
      'POST /follow': (b) => { this.follow(b.on !== false && b.on !== 'false', b.server); return { following: !!this.follower }; },
      'POST /stop': () => { setTimeout(() => this.stop(), 20); return {}; },
    };
    this.control = http.createServer((req, res) => {
      const url = new URL(req.url, 'http://x');
      const reply = (code, body) => {
        res.writeHead(code, { 'content-type': typeof body === 'string' ? 'text/plain; charset=utf-8' : 'application/json',
          'cache-control': 'no-store', 'access-control-allow-origin': '*', 'access-control-allow-headers': 'content-type' });
        res.end(typeof body === 'string' ? body : JSON.stringify(body));
      };
      if (req.method === 'OPTIONS') return reply(204, '');
      if (req.method === 'GET' && url.pathname === '/') return reply(200, HELP);
      // Commands may also be sent as GET with a query string, handy from a browser.
      const handler = routes[req.method + ' ' + url.pathname] || (req.method === 'GET' ? routes['POST ' + url.pathname] : null);
      if (!handler) return reply(404, { error: 'unknown command ' + url.pathname + ' (GET / lists them)' });
      const chunks = [];
      req.on('data', (c) => { if (chunks.length < 64) chunks.push(c); });
      req.on('end', () => {
        try {
          const body = {};
          for (const [k, v] of url.searchParams) body[k] = v !== '' && Number.isFinite(Number(v)) ? Number(v) : v === 'true' ? true : v === 'false' ? false : v;
          const text = Buffer.concat(chunks).toString('utf8').trim();
          if (text) Object.assign(body, JSON.parse(text));
          reply(200, Object.assign({ ok: true, time: this.sim.time }, handler(body)));
        } catch (e) {
          reply(400, { error: e.message });
        }
      });
    });
    return new Promise((resolve, reject) => {
      this.control.on('error', reject);
      this.control.listen(port, host || '127.0.0.1', () => resolve(this.control.address().port));
    });
  }
}

function pickMid(v) {
  return Array.isArray(v) ? (v[0] + v[1]) / 2 : v;
}

// ---------------------------------------------------------------------------------------
// The virtual technician: listens to the server's event stream and holds the probe on
// whichever calibration target the wall shows.

class Follower {
  constructor(runner, server) {
    this.runner = runner;
    this.server = server.replace(/\/+$/, '');
    this.holding = null;        // { key, id, since }
    this.wanted = null;         // key of the target the server is asking for
    this.touched = 0;
    this.connected = false;
    this._timers = new Set();
    this._stopped = false;
  }

  status() {
    return { server: this.server, connected: this.connected, holding: this.holding ? this.holding.key : null, touched: this.touched };
  }

  start() { this._connect(); }

  stop() {
    this._stopped = true;
    for (const t of this._timers) clearTimeout(t);
    this._timers.clear();
    if (this._req) this._req.destroy();
    this.runner.sim.release();
  }

  _later(ms, fn) {
    const t = setTimeout(() => { this._timers.delete(t); if (!this._stopped) fn(); }, ms);
    this._timers.add(t);
  }

  _connect() {
    if (this._stopped) return;
    let over = false;
    const again = () => {
      if (over) return;
      over = true;
      this.connected = false;
      this._later(1500, () => this._connect());
    };
    this._req = http.get(this.server + '/api/events', (res) => {
      if (res.statusCode !== 200) { res.resume(); return again(); }
      this.connected = true;
      this.runner.log('following calibration prompts from ' + this.server);
      let text = '';
      res.setEncoding('utf8');
      res.on('data', (chunk) => {
        text += chunk;
        let end;
        while ((end = text.indexOf('\n\n')) >= 0) {
          const block = text.slice(0, end);
          text = text.slice(end + 2);
          for (const line of block.split('\n')) {
            if (!line.startsWith('data:')) continue;
            let msg = null;
            try { msg = JSON.parse(line.slice(5)); } catch (e) { /* not ours */ }
            if (msg) this.onMessage(msg);
          }
        }
      });
      res.on('close', again);
      res.on('error', () => {});
    });
    this._req.on('error', again);
  }

  onMessage(msg) {
    const prompt = calibrationPrompt(msg);
    if (!prompt) return;
    const a = this.runner.args, sim = this.runner.sim;
    const key = prompt.touch ? prompt.key : null;
    if (key === this.wanted) return;
    this.wanted = key;
    // Whatever was asked before is over: take the probe off the wall.
    if (this.holding) {
      const held = this.holding;
      this.holding = null;
      this._later(300, () => sim.release(held.id));       // a person needs a moment to react
    }
    if (!prompt.touch) return;
    // Walk to the target, then press the probe on it. Give up and try again if the wall has
    // not moved on after a while (the server may not have seen the probe).
    const reach = (a.reaction === undefined ? 1.2 : a.reaction) * 1000;
    const press = () => {
      if (this.wanted !== key) return;
      // The probe named on the command line, else the one the server says it expects.
      // (The server's "tube", a tube or bottle held end-on, is the simulator's cylinder.)
      const kinds = ['ball', 'cylinder', 'fist', 'hand'];
      const asked = prompt.probe === 'tube' ? 'cylinder' : prompt.probe;
      const probe = a.probe || (kinds.includes(asked) ? asked : 'ball');
      const diameter = a.diameter !== undefined ? pickMid(range(a.diameter)) : (prompt.diameter || 0.15);
      const truth = sim.hold({ u: prompt.u, v: prompt.v, probe, diameter, aimSd: a['aim-sd'] });
      this.holding = { key, id: truth.id };
      this.touched++;
      this.runner.log('holding the probe at u=' + prompt.u.toFixed(3) + ' v=' + prompt.v.toFixed(3) +
        ' (really at ' + truth.actual.u.toFixed(3) + ', ' + truth.actual.v.toFixed(3) + ')');
      this._later(8000, () => {
        if (this.wanted !== key || !this.holding || this.holding.id !== truth.id) return;
        sim.release(truth.id);
        this.holding = null;
        this._later(1500, press);
      });
    };
    this._later(reach, press);
  }
}

// ---------------------------------------------------------------------------------------

async function main() {
  let args;
  try {
    args = parseArgs(process.argv.slice(2));
  } catch (e) {
    console.error(e.message);
    process.exit(2);
  }
  if (args.help) { console.log(HELP); return; }
  const runner = new Runner(args);
  try {
    for (const name of String(args.scenario || 'empty').split(',')) runner.scenario(name.trim());
    if (args.fast) {
      if (args.seconds === undefined) throw new Error('--fast needs --seconds');
      if (!args.record && !args.truth) throw new Error('--fast needs --record or --truth, otherwise it produces nothing');
      runner.runFast(args.seconds);
      runner.log('wrote ' + runner.sent + ' packets (' + args.seconds + ' s)' + (args.record ? ' to ' + path.resolve(args.record) : ''));
      return;
    }
    if (args.control !== 'off') {
      const wanted = args.control === undefined ? 8377 : Number(args.control);
      if (!Number.isInteger(wanted) || wanted < 0) throw new Error('--control needs a port number or "off"');
      let port;
      try {
        port = await runner.startControl(wanted, args['control-host']);
      } catch (e) {
        throw new Error('control port ' + wanted + ': ' + e.message + ' (another simulator running? use --control 0 or --control off)');
      }
      // Always printed, also with --quiet: with "--control 0" this line is how a script learns the port.
      console.log('control port: http://' + (args['control-host'] || '127.0.0.1') + ':' + port + '/');
    }
    const d = runner.sim.describe();
    runner.log('simulated PAVO: ' + d.scanner.pointsPerRev + ' points per revolution at ' + d.scanner.revHz + ' Hz, plane ' +
      (d.plane.offset * 100).toFixed(0) + ' cm from the wall, sending to ' + (args.to || '127.0.0.1:' + pavo.PORT));
    process.on('SIGINT', () => runner.stop());
    process.on('SIGTERM', () => runner.stop());
    await runner.runRealTime();
  } catch (e) {
    runner.stop();
    console.error(e.message);
    process.exit(1);
  }
}

if (require.main === module) main();

module.exports = { Runner, Follower, calibrationPrompt, parseArgs, simOptions, HELP };
