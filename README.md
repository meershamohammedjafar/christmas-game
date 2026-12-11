# Christmas Star Challenge

A ball-throwing game for a 5 m × 2 m LED wall (2000 × 800 px). Players throw soft balls at the screen; gold stars roam a snowy night sky and burst when hit.

- **Hit every star** within the time limit: Santa opens a gift box and reveals the main prize.
- **Miss by one star**: a smaller gift box reveals the small prize.
- **Fewer**: "Time's up", no prize.

The game lives in one file, `demo.html`. It is also published as a claude.ai artifact for previews. A LiDAR sensor under the picture finds where the balls land; without it, mouse clicks and taps stand in for balls.

## Run it at the venue

Requires Node 18 or newer. No install step.

On the Windows wall PC, double-click **`start.bat`**. It starts the server with the ball sensor and opens Chrome (or Edge, when Chrome is not installed) full screen on the game with sound allowed (`start.bat nosensor` does the same without the sensor). Set the display to 2000 × 800.

By hand:

```bash
node server.js --lidar          # with the ball sensor (UDP port 2368)
node server.js                  # without a sensor: clicks, taps and the remote's test throws
node server.js --replay f.pavo  # the sensor replaced by a recording
```

Start the wall browser with `start.bat` (kiosk mode, sound allowed, its own profile folder); see docs/SENSOR.md for the same by hand. On the wall PC, open only `/sensor` and `/remote` in other windows, never a second `http://localhost:8080` or `/calibrate`: every game page counts as the wall, and a calibration accepted while a second one is open can store the wrong picture size. Options given to `start.bat` other than `nosensor` replace its default `--lidar`, so include it (`start.bat --lidar --lidar-port 2369`).

| Page | For | Address |
| --- | --- | --- |
| Game | the wall | `http://localhost:8080` |
| Remote | the operator's phone or iPad | `http://<wall PC>:8080/remote` |
| Sensor page | the technician's phone: sensor state, set-up in six steps, settings | `http://<wall PC>:8080/sensor` |
| Set-up page | shown on the wall by itself during set-up | `http://localhost:8080/calibrate` |

The server prints the phone addresses when it starts. Phones must be on the same Wi-Fi as the wall PC. The sensor page and the set-up page exist only when the server runs with `--lidar` or `--replay`.

The remote can start a game, move to the next player, end a game, preview both prize reveals, change settings, upload prize images and send test throws. Uploaded prize images are stored in `uploads/`, and the settings changed from the remote in `uploads/game-settings.json`, so a wall browser that forgets its storage when it closes (Edge in kiosk mode) gets them back when it starts. The day's game statistics are still kept only in the wall browser. With the sensor on, it also shows whether the sensor is working.

## The ball sensor

A Siminics PAVO 2D LiDAR sits on the strip under the picture and sweeps a flat fan of laser light just in front of the wall. The server turns each ball that crosses it into a hit for the game. Setting it up takes six steps from a phone: measure the empty wall, press a ball on eight targets, check and save, check by touch, throw test, quiet check.

**[docs/SENSOR.md](docs/SENSOR.md)** covers mounting, which balls to use, the network and Windows Firewall, the six steps, daily start-up, troubleshooting and recordings. **[docs/detection-study.md](docs/detection-study.md)** holds the simulated detection rates behind its advice.

In short: soft foam balls of 12 cm or more (15 cm if hard throws must count as surely as gentle ones), light-coloured and matt; the laser fan about three quarters of a ball diameter in front of the LED face; always start the wall browser the same way, because the calibration holds for one picture size.

## Operator controls

| Key | Action |
| --- | --- |
| Space | Start game |
| N | Next player |
| E | End game |
| O | Operator panel |
| M | Sound on or off |
| F | Full screen |

Settings (panel or remote): game time, number of stars, star speed, star size, hit tolerance, how a game starts (operator or a throw at the start star), auto reset, main prize name and image, small prize on/off with its name and image, sound, and whether operator buttons show on the wall.

## Sending hits from another program

The sensor bridge is built in, but any program can report a ball. In the page:

```js
window.starHit(x, y)         // x and y from 0 to 1 across and down the screen
window.starHit(x, y, true)   // the ball is already on the wall: burst at once, no fly-in
```

Or over the network:

```bash
curl -X POST http://localhost:8080/api/send \
  -H 'content-type: application/json' \
  -d '{"t":"cmd","d":{"c":"hit","x":0.42,"y":0.35}}'
```

Add `"landed":true` inside `d` for a ball that has already landed.

## Without hardware

A simulator stands in for the sensor and the stage. It sends the same network packets as the real unit:

```bash
node server.js --lidar                                              # terminal 1
node tools/pavo-sim.js --to 127.0.0.1:2368 --scenario throws        # terminal 2: random throws
node tools/pavo-sim.js --to 127.0.0.1:2368 --scenario follow        # or: press the ball on the targets the set-up shows
```

`node tools/pavo-sim.js --help` lists the scenes and the control port. `npm test` runs the test suite (about 40 seconds). `node tools/detection-study.js --quick` reruns a short version of the detection study.

## Files

| File | What it is |
| --- | --- |
| `demo.html` | The whole game, operator panel and remote (an HTML fragment; `server.js` wraps it into a page) |
| `server.js` | Venue server: serves the pages, relays remote commands, stores prize images, runs the sensor bridge |
| `start.bat` | One double-click start for the Windows wall PC |
| `calibrate.html` | Set-up page shown on the wall |
| `sensor.html` | Technician page for a phone, tablet or laptop |
| `lidar/pavo.js` | The sensor's packet format, sweeps, recordings |
| `lidar/detect.js` | Empty-wall model, ball detection, one hit per ball |
| `lidar/calib.js` | Calibration maths: sensor metres to picture pixels |
| `lidar/bridge.js` | Ties it together: sensor input, set-up steps, settings, storage |
| `lidar/sim.js`, `tools/pavo-sim.js` | Simulator of the sensor and the stage |
| `tools/detection-study.js` | Detection study run on the simulator |
| `test/` | Tests (`npm test`) |
| `docs/` | Sensor guide and detection study |
| `assets/` | Source SVG art that is inlined into `demo.html`, and the win music |
| `uploads/` | Prize images uploaded at the venue (not committed) |
| `lidar-data/` | Calibration, settings and recordings made at the venue (not committed) |

## Status

Demo quality. The Santa artwork is vector art drawn for this demo; a produced animation can replace it.

**The ball sensor is tested on a simulator only.** The bridge, the set-up steps and the pages have run end to end against simulated sensor packets and against one recording of a real sensor on a small screen. Nothing has been tried on the real wall, with a live sensor at the venue, with real balls, or on Windows. The detection rates in the documents are simulation results. Plan time on site for the set-up steps and a throw test with the real balls before the first public game.
