# What changed

Since the build that is on the wall PC now (commit 6e0206b). It follows what the first days
on site showed: the sensor is fixed at floor level with its beam 11 cm in front of the LEDs,
the balls are 9 cm, the PC has one screen (the wall), Edge only, and no phone can reach it.

None of this has been run on Windows, with the real sensor or with real balls by its
authors. It has been run on the simulator set to the site's measurements, in Chromium, and
through the automated tests (`npm test`).

**Your files keep working.** The calibration, the empty-wall measurement, the settings
(`lidar-data/`) and the game settings and prize images (`uploads/`) are read as they are.
If the calibration on the PC was made in a normal browser window (the sensor page showed
"was 1992 x 668 when calibrated"), it does not fit the full-screen picture: do steps 1 to 3
again in full screen. The page now says exactly that.

## Set-up without a phone, on the wall itself

- **Ctrl+Alt+S** on the game opens the sensor set-up on the wall. Every step has a key, and
  each screen shows its keys: measure the empty wall, mark the targets, skip, redo, finish,
  accept, cancel, touch check, throw test with the number thrown, quiet check, back to the
  game. One full set-up is about 15 key presses and no tab switch. A single stray key during
  a game cannot open it. The operator panel (key O) has a button for it too.
- While the set-up page is on the wall, the game's own keys do nothing. Before, Space or
  Enter started a game underneath that nobody could see.
- The sensor page knows when it is open on the wall PC ("the game server on this PC" instead
  of "check the Wi-Fi"), no longer flashes "No connection" each time its tab comes to the
  front, and uses the whole width of the wall. The buttons that finish a step come before
  the long lists.
- A button or key that gets no answer says so after six seconds (too many pages of the game
  open in one browser was a silent dead end). The remote and the preview of the set-up page
  let go of their connection while they are in a background tab.

## What you hold on the targets

- New choice **"A tube or bottle held end-on"**, with its thickness. A ball that does not
  reach the sensor's beam (9 cm ball, beam at 11 cm) cannot be used for the set-up: the
  sensor would measure the hand behind it. The set-up no longer starts with it and says what
  to use instead, on the wall and on the sensor page.
- A tube that is too thin for the far targets (under about 6 cm on this wall) is refused
  with the thickness that works. This is the 4 cm tube that got stuck on target 2.
- When a target is not taken, the hint says what the sensor sees: too thin (with the width it
  measured), not the size that was entered, too wide (a hand or arm in the beam), seen only
  now and then, something standing in between, something lying at the foot of the wall.
  "Not seen" is left for "nothing is there".
- The hint "check Wall width" no longer appears for a probe that is in the right place but
  seen unsteadily.
- A probe that was missed in some sweeps while it was being settled can be taken again
  (before, the ring stayed full for ever without a word).
- Only a probe at the distance the wall width gives is taken as target 2. The last build
  also took a tube resting on the wall on the way, or a ball on the carpet.
- A thing lying in the sensor's view (a ball on the carpet, a foot) is not taken for the
  probe: anything level with the sensor is left out on the first two targets, and whatever
  was taken by mistake and does not move for ten seconds is dropped and ignored.
- The touch check tells you to hold the tube, and says that a 9 cm ball held on the wall
  shows no mark.
- Key 1 on the wall (the empty wall alone) ends with "Empty wall measured", or says that it
  did not work. The throw test on the wall says what share to expect from balls that end
  short of the beam. A key held down acts once.

## The result of a set-up

- A picture that leans on one row is no longer taken for a stretched picture. (A tube held
  differently on the upper and lower targets could double the error.) A setting brings the
  old behaviour back for a wall that really shows a stretched picture.
- New settings "Sensor below the bottom edge" and "Sensor from the left edge" (tape
  measure). With them, a set-up that is off by the same amount everywhere is caught: the
  result says how many centimetres too high, low, left or right the hits will land.
- The remark on a wrong wall width names the likely causes (the size of what you hold, a
  picture that does not fill the wall) instead of only "enter it in the settings".
- On the wall, a result with a remark is laid out between the rows of targets. Before, a
  remark of three lines was printed across the numbers of the upper row.

## The picture on the wall

- **A browser window that the picture does not fill** (a normal Edge window with tabs: black
  bars left and right) is named on the wall, on the sensor page and on the remote. A set-up
  is not started in it unless asked a second time, and if it is done all the same, the
  result says "the wall browser was not full screen" instead of asking for another wall width.
- The window size kept with a calibration is the one the targets were shown at, not the one
  at the moment of "accept". A window that changes size between two targets makes the result
  red.
- The red "picture changed size" banner gives advice that fits: it tells a calibration made
  in a normal window from a wall browser that has left full screen.
- Zooming a page (Ctrl and +) no longer raises that banner: sizes are compared as they are
  on the wall.
- The wall's own set-up menu (Ctrl+Alt+S) says the same in red, "Calibrate again", with what
  to do. On a PC whose only screen is the wall, the banner on the sensor page may never be
  seen.
- The sensor page knows whether the game is open on the wall PC, open twice, or in a
  background tab.
- With the sensor on, the game's own "Full screen" button and the F key are switched off
  (that kind of full screen ended at every tab switch and changed the picture's size). Use
  start.bat or F11.

## Balls smaller than the beam distance

- The remark about ball size and beam distance now gives both ways out and what to expect:
  for 9 cm balls at 11 cm, about two ordinary throws in three; balls of 14 cm or more are
  seen best. It no longer tells you to move a beam that cannot be moved.
- No change to detection itself. The simulator shows it at its limit: 28 % of 9 cm balls at
  ordinary speed return no laser point at all. No ball was counted twice in 100,000
  simulated throws, provided the real beam distance is entered.

## Balls lying by the sensor

- New remark **"Something close to the sensor hides about N % of the wall"**, on the sensor
  page, the remote and the wall, after a ball has lain within about 30 cm of the sensor for
  five seconds. It goes away when the ball is picked up. Detection is not changed by it.
- If something lay there while the empty wall was measured, the sensor page says so and asks
  for step 1 again.

## The game

- Settings and prize images changed on the wall's own operator panel are kept by the server,
  like those from the remote. Before, they were lost when Edge closed, and an older value
  from the remote came back at every reload.
- After a slider, a tick box or a list in the panel was used, Escape, O, Space and N work
  again.
- The mouse pointer leaves the picture after three seconds without movement.
- With the sensor on, the line "Demo: click or tap a star" no longer shows on the wall. Its
  corner now holds one line when balls cannot count: "Ball sensor offline", "not set up
  yet", or that the picture is not the size it was calibrated at, each with "Ctrl+Alt+S".
  The corner is empty when the sensor works.
- The game asks the browser to keep the display on. (Set the Windows power settings as well:
  FIRST-TEST.md, 1.7.)
- A game started from the remote while the game is behind another tab or window: the remote
  says that nobody can see it.

## Server and start.bat

- A damaged or hand-edited `calibration.json` could stop the server every time a page
  connected, and start.bat restarted it into the same fault. Bad entries are now left out
  with a remark, and nothing a page asks for can stop the server.
- **start.bat again while the game runs** starts no second server and no second game page:
  it opens the wall browser again if that was closed, and otherwise does nothing. The window
  that reports a taken port closes by itself.
- start.bat says when `server.js` is not next to it (started from inside the zip), is written
  so that a folder name with `&` does not break it, and gives Chrome a profile folder of its
  own (Edge keeps the one it has). As before, start.bat has been read line by line but not
  run on Windows.
- A save that Windows refuses for a moment is tried again; if it still fails the button says
  so, and the newest data is picked up at the next start.
- When another program holds the sensor's network port (PavoView left open), the sensor
  page and the wall say so in a sentence, instead of "Sensor input: EADDRINUSE" and a list
  of other things to check.
- The server window says when the recording after `--replay` does not exist, and when a
  sensor option was given without `--lidar`.
- Recording files are named after the PC's own date and time (they were in world time).
- A touch check that is being used no longer falls back to the game after 20 minutes.
- A page that stops reading (a dialog left open) no longer makes the server's memory grow.

## Documents

- FIRST-TEST.md and docs/SENSOR.md describe the site as it is: the fixed sensor at floor
  level, the beam at 11 cm, what to expect from 9, 12 and 15 cm balls, the tube, working on
  one PC with the keyboard, Edge, the firewall block rules, the Wi-Fi that keeps the phone
  out and the hotspot way round it, the power settings.
- Corrected: balls on the floor do matter with a sensor at floor level; the replay example
  used the PC's address where the sensor's belongs.

## Left out

- **Moving a detected position against the ball's direction.** Hits of balls caught on the
  way out lie 6 to 8 cm past the place they touched. One sweep does not show the direction,
  so there is nothing reliable to correct with. A star's hit radius is about 37 cm.
- **Making an older game page go blank when the game is opened a second time.** It could
  blank the wrong one, the wall. The pages report "open 2 times" instead, and start.bat no
  longer opens a second one.
- **Holding back a game started from the remote until the game is in front.** If Windows
  ever reported the full-screen window as hidden by mistake, no game could be started. The
  remote warns instead.
- **Keeping the day's statistics on the server.** They are still lost when Edge's kiosk
  window closes.
- **The canopy at the top edge.** If it reaches into the picture's top few centimetres, as
  the photos of the sensor page suggest, balls there are seen less often. Only the touch
  check shows it (red shading); nothing new warns about it.
