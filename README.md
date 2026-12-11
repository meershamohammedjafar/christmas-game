# Christmas Star Challenge

A ball-throwing game for a 5 m × 2 m LED wall (2000 × 800 px). Players throw soft balls at the screen; gold stars roam a snowy night sky and burst when hit.

- **Hit every star** within the time limit: Santa opens a gift box and reveals the main prize.
- **Miss by one star**: a smaller gift box reveals the small prize.
- **Fewer**: "Time's up", no prize.

The game lives in one file, `demo.html`. It is also published as a claude.ai artifact for previews. A LiDAR sensor under the picture finds where the balls land; without it, mouse clicks and taps stand in for balls.

Setting it up at the venue for the first time: **[FIRST-TEST.md](FIRST-TEST.md)**. What changed since the last build: **[CHANGES.md](CHANGES.md)**.

## Run it at the venue

Requires Node 18 or newer. No install step.

On the Windows wall PC, double-click **`start.bat`**. It starts the server with the ball sensor and opens Edge (or Chrome, where it is installed) full screen on the game with sound allowed (`start.bat nosensor` does the same without the sensor). Set the display to 2000 × 800. Starting it again while it runs starts nothing twice: it opens the wall browser again if that was closed.

By hand:

```bash
node server.js --lidar          # with the ball sensor (UDP port 2368)
node server.js                  # without a sensor: clicks, taps and the remote's test throws
node server.js --replay f.pavo  # the sensor replaced by a recording
```

Start the wall browser with `start.bat` (kiosk mode, sound allowed, its own profile folder); see docs/SENSOR.md for the same by hand. The picture must fill the wall: in a normal browser window, press F11. On the wall PC, open only `/sensor` and `/remote` in other windows, never a second `http://localhost:8080` or `/calibrate`: every game page plays and counts on its own (the sensor page and the remote say so when it happens). Options given to `start.bat` other than `nosensor` replace its default `--lidar`, so include it (`start.bat --lidar --lidar-port 2369`).

| Page | For | Address |
| --- | --- | --- |
| Game | the wall | `http://localhost:8080` |
| Remote | the operator's phone or iPad, or a second window on the wall PC | `http://<wall PC>:8080/remote` |
| Sensor page | the technician: sensor state, set-up in six steps, settings | `http://<wall PC>:8080/sensor` |
| Set-up page | shown on the wall by itself during set-up; has keys for every step | `http://localhost:8080/calibrate` |

The server prints the phone addresses when it starts. Phones must be on the same network as the wall PC, and the network must let them reach it (many office Wi-Fi networks do not: use the phone's hotspot, or no phone). The sensor page and the set-up page exist only when the server runs with `--lidar` or `--replay`.

**No phone, one screen:** everything can be done on the wall PC. Ctrl+Alt+S on the game opens the sensor set-up with keys for every step; games start with Space; the sensor page and the remote open in a second browser window (`http://localhost:8080/sensor`, Alt+Tab to switch). See docs/SENSOR.md, "One PC, one screen, no phone".

The remote can start a game, move to the next player, end a game, preview both prize reveals, change settings, upload prize images and send test throws. Uploaded prize images are stored in `uploads/`, and the game settings in `uploads/game-settings.json`, whether they were changed on the remote or on the wall's own operator panel, so a wall browser that forgets its storage when it closes (Edge in kiosk mode) gets them back when it starts. The day's game statistics are still kept only in the wall browser. With the sensor on, the remote also shows whether the sensor is working.

## The ball sensor

A Siminics PAVO 2D LiDAR under the picture sweeps a flat fan of laser light just in front of the wall. The server turns each ball that crosses it into a hit for the game. Setting it up takes six steps, from a phone or from the wall PC's keyboard: measure the empty wall, hold a ball or a tube on eight targets, check and save, check by touch, throw test, quiet check.

**[docs/SENSOR.md](docs/SENSOR.md)** covers the site, which balls to use, the network and Windows Firewall, the six steps, daily start-up, troubleshooting and recordings. **[docs/detection-study.md](docs/detection-study.md)** holds the simulated detection rates behind its advice.

In short, for the site as it is (sensor fixed at floor level, its beam 11 cm in front of the LEDs):

- Soft foam balls, light-coloured and matt. **14 cm or more** to count every ordinary throw; with the 9 cm balls about two ordinary throws in three count and half of the hard ones, whatever the settings (simulated).
- For the set-up, a 9 or 12 cm ball does not reach the beam: hold **a stiff tube or bottle end-on**, 6 cm thick or more, and enter its thickness.
- Keep the carpet by the sensor clear: a ball lying within 30 cm of it hides part of the wall (the pages say so).
- The picture must fill the wall, always the same way: start.bat's full-screen window, or F11. The calibration holds for one picture size.

## Operator controls

| Key | Action |
| --- | --- |
| Space | Start game |
| N | Next player |
| E | End game |
| O | Operator panel |
| M | Sound on or off |
| F | Full screen (without the ball sensor; with it, use F11 or start.bat) |
| Esc | Close the operator panel |
| Ctrl+Alt+S | Ball sensor set-up on the wall, with keys for every step (sensor on) |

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

The site as it is (sensor at floor level, beam at 11 cm, 9 cm balls): add `--sensor-below 0.37 --offset 0.11 --diameter 0.09` to the simulator's line.

`node tools/pavo-sim.js --help` lists the scenes and the control port. `npm test` runs the test suite (about 40 seconds). `node tools/detection-study.js --quick` reruns a short version of the detection study.

## Files

| File | What it is |
| --- | --- |
| `demo.html` | The whole game, operator panel and remote (an HTML fragment; `server.js` wraps it into a page) |
| `server.js` | Venue server: serves the pages, relays remote commands, stores prize images, runs the sensor bridge |
| `start.bat` | One double-click start for the Windows wall PC |
| `calibrate.html` | Set-up page shown on the wall |
| `sensor.html` | Technician page for a phone, tablet, laptop or a second window on the wall PC |
| `lidar/pavo.js` | The sensor's packet format, sweeps, recordings |
| `lidar/detect.js` | Empty-wall model, ball detection, one hit per ball |
| `lidar/calib.js` | Calibration maths: sensor metres to picture pixels |
| `lidar/bridge.js` | Ties it together: sensor input, set-up steps, settings, storage |
| `lidar/sim.js`, `tools/pavo-sim.js` | Simulator of the sensor and the stage |
| `tools/detection-study.js` | Detection study run on the simulator |
| `test/` | Tests (`npm test`) |
| `docs/` | Sensor guide and detection study |
| `FIRST-TEST.md`, `CHANGES.md` | First set-up on the wall PC; what changed since the last build |
| `assets/` | Source SVG art that is inlined into `demo.html`, and the win music |
| `uploads/` | Prize images uploaded at the venue (not committed) |
| `lidar-data/` | Calibration, settings and recordings made at the venue (not committed) |

## Status

Demo quality. The Santa artwork is vector art drawn for this demo; a produced animation can replace it.

**The ball sensor is tested on a simulator only.** The bridge, the set-up steps and the pages have run end to end against simulated sensor packets and against one recording of a real sensor on a small screen. At the site, the build before this one was started on the wall PC and received the sensor; what was learned there (see docs/SENSOR.md) went into this build, but this build itself has not been run on Windows, with the real sensor or with real balls by its authors. The detection rates in the documents are simulation results. Plan time on site for the set-up steps and a throw test with the real balls before the first public game.
