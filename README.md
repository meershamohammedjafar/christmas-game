# Christmas Star Challenge

A ball-throwing game for a 10 m LED wall (2000 × 800 px). Players throw real balls at the screen; gold stars roam a snowy night sky and burst when hit.

- **Hit every star** within the time limit: Santa opens a gift box and reveals the main prize.
- **Miss by one star**: a smaller gift box reveals the small prize.
- **Fewer**: "Time's up", no prize.

Everything lives in one file, `demo.html`. It is also published as a claude.ai artifact for previews.

## Run it at the venue

Requires Node 18 or newer. No install step.

```bash
node server.js
```

- On the wall PC open `http://localhost:8080` in Chrome and press **F** (or the Full screen button). Set the display to 2000 × 800.
- On a phone or iPad on the same Wi-Fi open the `/remote` address the server prints.

The remote can start a game, move to the next player, end a game, preview both prize reveals, change settings, upload prize images and send test throws. Uploaded prize images are stored in `uploads/`.

Kiosk tip: `chrome --kiosk --autoplay-policy=no-user-gesture-required http://localhost:8080` starts full screen with sound enabled.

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

## Connecting the ball sensor

Mouse clicks and taps stand in for ball impacts. The sensor bridge only has to call one function in the page:

```js
window.starHit(x, y)   // x and y from 0 to 1 across and down the screen
```

Or, with the server running, post a hit from any process on the network:

```bash
curl -X POST http://localhost:8080/api/send \
  -H 'content-type: application/json' \
  -d '{"t":"cmd","d":{"c":"hit","x":0.42,"y":0.35}}'
```

Planned next: a LiDAR reader (hit detection on a laser plane in front of the wall) and a calibration screen that maps sensor coordinates to the 0 to 1 screen coordinates.

## Files

| File | What it is |
| --- | --- |
| `demo.html` | The whole game, operator panel and remote (an HTML fragment; `server.js` wraps it into a page) |
| `server.js` | Venue server: serves the game, relays remote commands, stores prize images |
| `assets/` | Source SVG art that is inlined into `demo.html` |
| `uploads/` | Prize images uploaded at the venue (not committed) |

## Status

Demo quality. The Santa artwork is vector art drawn for this demo; a produced animation can replace it. Sound is synthesised in the browser.
