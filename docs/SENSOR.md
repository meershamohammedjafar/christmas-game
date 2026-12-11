# The ball sensor

How to connect, set up and look after the LiDAR that turns ball impacts into hits.

**Status.** At the site, the build before this one was started on the wall PC and received
the sensor: the commissioning photos show 31 sweeps a second, a completed set-up and counted
hits. That is all that is known from the real installation. Everything else here, this
build's changes included, has run against a simulator only (`lidar/sim.js`, a model of the
sensor and of this stage fed with real network packets, and one recording of a real PAVO
unit looking at a small touch screen). The people who wrote the software have not run any
of it on Windows, with the real sensor or with real balls. Treat every number below as a
starting point and let the throw test on site (step 5) decide.

## The site this is written for

- LED wall 5.0 m wide and 2.0 m tall, shown as exactly 2000 x 800 pixels (2.5 mm a pixel).
- Under the picture a black strip about 0.4 m tall, then the carpeted stage floor.
- A dark sloped canopy starts at the top edge of the picture, so nothing can be mounted above.
- A loudspeaker on a subwoofer at each side edge, just outside the picture.
- Players throw from the venue floor in front of the stage, about 3 m from the wall.
- The LEDs are exposed: **soft foam balls only.**
- **The sensor is fixed and cannot be moved.** It stands on the carpet at the foot of the
  strip, in the middle of the wall's width, looking up: 0.35 to 0.4 m below the bottom edge
  of the picture. Its beam passes about **11 cm** in front of the LED face.
- The wall PC runs Windows 11 with Microsoft Edge (no Chrome). The wall is its only screen.
  The sensor is 192.168.10.150 and sends to the PC at 192.168.10.67.
- The office Wi-Fi does not let a phone reach the PC, so everything is operated on the wall
  PC itself, with its keyboard.

Wall width, height and the height of the picture above the stage floor are settings on the
sensor page, in case a measurement differs.

## How it works, in four sentences

The sensor (a Siminics PAVO) sweeps a flat fan of laser light, 31 times a second, a few
centimetres in front of the wall and parallel to it. A ball on its way to the wall passes
through that fan, touches the wall and leaves again, all in 10 to 40 thousandths of a
second, so it is usually caught in one sweep only, and sometimes in none. The server
compares every sweep with the empty wall, takes a ball-sized bump as a hit at once, and
sends its position to the game. The calibration tells it where on the picture a position
in the sensor's view is.

## What the fixed mounting means

Two things follow from where the sensor stands, and both were outside what the software was
first written for.

**The beam is far out for small balls.** A ball is in the fan from the moment its front
reaches it until its back leaves on the rebound. A 9 cm ball that touches the wall ends 2 cm
short of a beam 11 cm out: it is never in the beam while it is on the wall, only for an
instant on the way in and again on the way out. At ordinary throwing speed that instant
falls between two sweeps about one time in three, and no setting can change that.

Share of throws that become hits **with the beam fixed at 11 cm**, one sensor, on the
simulator (1000 throws per cell over the whole wall, 0 to 40 degrees off straight):

| Ball | 5 m/s (gentle) | 8 m/s | 10 m/s (ordinary) | 15 m/s (hard) | 20 m/s |
| --- | --- | --- | --- | --- | --- |
| 9 cm | 99.9 % | 80.1 % | 68.7 % | 57.5 % | 47.1 % |
| 12 cm | 99.9 % | 95.4 % | 88.9 % | 79.3 % | 68.2 % |
| 13 cm | | | 97 % | 92 % | 82 % |
| 14 cm | | | 100 % | 97 % | 86 % |
| 15 cm | 99.9 % | 100 % | 100 % | 97.1 % | 85.7 % |

- **The ball is the lever.** From 14 cm on, every ordinary throw counts; bigger than 14 cm
  brings nothing more, because the time in the beam then depends on the 11 cm, not on the ball.
  The rule: beam distance divided by 0.78.
- **Softer balls that bounce less help as much as size.** A 9 cm ball that leaves the wall
  with 15 to 35 % of its speed scores 99.5 / 97.4 / 81.8 % at 8 / 10 / 15 m/s in the
  simulator; one that leaves with 60 to 80 % scores 60 / 57 / 51 %. This rests on the
  simulator's model of a bounce, not on a measured ball.
- **Settings do not help.** The finer 0.24 degree mode of the sensor gains 0 to 4 points,
  counting one-beam sightings 0 to 3, everything else nothing. At 10 m/s, 28 % of 9 cm balls
  return no laser point at all.
- **A second sensor** lifts 9 cm balls to 99.5 / 92.9 / 88.0 / 79.7 / 71.2 %, about what one
  sensor does with a 12 cm ball.
- **No ball is counted twice**, in about 100,000 simulated throws, as long as "Sensor beam
  distance from the wall" holds the real 11 cm: the distance within which two sightings are
  one ball (44 cm) is worked out from it. Two different balls that land within 35 cm and a
  tenth of a second of each other are one hit.
- **Where the hit lands.** A ball caught on the way in is marked 2 to 3 cm before the place
  it touches; one caught on the way out 6 to 8 cm past it (19 cm in the worst twentieth, more
  for throws at a slant). With 9 cm balls most hits are of the second kind. A star's hit
  radius is about 37 cm, so this mostly holds; a 15 cm ball halves it. One sweep does not show
  which way a ball is moving, so the software cannot correct it.

The sensor page says the same in one remark when ball size and beam distance are entered,
and the throw test (step 5) shows what the real balls do.

**Balls on the carpet are level with the sensor.** With the sensor on the floor, a ball that
comes to rest at the foot of the strip can lie in the beam.

- It is never a hit: in the simulator not one false hit came from balls lying in the beam,
  and none from 4000 throws that landed 10 cm or more below the picture. A ball that lands
  up to 10 cm below the bottom edge counts as a hit at the edge about one time in seven.
- Further than half a metre from the sensor it hides nothing. **Within about 30 cm of the
  sensor it hides a wedge of the wall** (3 to 10 % of the picture; a ball on or right against
  the sensor a quarter or more), and every throw into that wedge is missed while it lies
  there. The software notices after about five seconds: the sensor page lists "Something
  close to the sensor hides about N % of the wall", and the remote shows "part of the wall is
  hidden". The remark goes away by itself when the ball is picked up. A low deflector, or a
  rule that staff clear the area by the sensor between players, keeps it from happening.
- The same ball lying there **while the empty wall is measured** becomes part of that
  measurement, and its wedge stays blind after it is gone. The sensor page then says that
  something stood in the sensor's view and asks for step 1 again. Clear the floor at the foot
  of the wall before step 1.
- **During the set-up**, a ball on the carpet or the tip of a shoe could be mistaken for the
  thing held on the targets. Anything level with the sensor is left out for the first two
  targets (hint: "Something lying at the foot of the wall"), and whatever was taken by
  mistake and then does not move for ten seconds is dropped and ignored; the wall says so.
  That also happens to a tube that is kept on the ring ten seconds after "Got it": take it
  off and hold it on the ring again.

Not checked by the software: the photos of the sensor page show the canopy just inside the
top edge of the picture. If that is so, the top 15 cm of the wall is seen less well (in the
simulator 48 % instead of 62 % of 9 cm balls at 10 m/s there). The touch check (step 4)
shades in red what the sensor cannot watch.

## Mounting, where it can be chosen

At this site there is nothing to choose. For another wall:

**Where.** On the strip under the picture, in the middle of the wall's width, with the
sensor's window 15 to 20 cm below the bottom edge of the picture, front mark pointing up.

- It has to be at least 15 cm from the picture, because the sensor measures nothing nearer
  than 10 cm, and a ball right in front of it hides a wide wedge of the wall.
- Above the floor is better than on it: balls lying on the floor are then under the sensor
  and hide nothing.
- From there the farthest picture corners are 3.3 m away and the beams are 2.8 cm apart, so
  a 12 cm ball gets at least three beams anywhere on the wall.

**The beam's distance from the wall** is the one measurement that decides how many balls
are seen. It belongs at about three quarters of the ball's diameter, measured from the face
of the LEDs (not from the strip, if the two are not flush):

| Ball | Beam distance from the LED face |
| --- | --- |
| 12 cm | 9.5 cm |
| 15 cm | 11.5 cm |

Once the fan is nearly a full ball diameter out, a ball on the wall barely reaches it, and
detection drops by 5 to 12 points within one centimetre. Too close costs a few points per
centimetre. With the beam at its best distance for each ball, the simulation study
(`docs/detection-study.md`) gives:

| Ball | 5 m/s | 10 m/s | 15 m/s | 20 m/s |
| --- | --- | --- | --- | --- |
| 7 cm | 99.6 % | 85.7 % | 68.4 % | 59.8 % |
| 10 cm | 100 % | 97.8 % | 84.4 % | 73.5 % |
| 12 cm | 99.8 % | 99.1 % | 91.6 % | 79.8 % |
| 15 cm | 99.3 % | 99.8 % | 97.4 % | 87.2 % |

The fan must also be parallel to the wall. Over the 2.4 m from a floor-level sensor to the
top edge, a quarter of a degree of lean is 1 cm. According to the maker's data sheet the
laser leaves 52.6 mm above the sensor's base, and units differ by up to 1 degree in the
direction of the fan: measure it (step 4 says how) and enter what it is.

**Balls.** Soft foam, light-coloured and matt (white, yellow, light colours). No black,
dark, glossy or transparent balls: the sensor may not see them.

**Guard.** The sensor is in the firing line. Fit a rigid cover that takes hits from the
front and leaves the sensor's view upwards and sideways free, and fix it to the strip or
the floor, not to the sensor or its bracket: a ball that hits the bracket shakes the sensor,
and a shaken sensor sees the surroundings move. Nothing of the guard may stand in the fan.

**Around the wall.** The loudspeakers stay where they are; the sensor learns them as part
of the empty scene. Whenever they, a stand or a decoration near the wall are moved, measure
the empty wall again (step 1). Nothing may reach in front of the picture itself.

## Network and Windows

1. **Cable.** The sensor has an Ethernet port (100 Mbit) and needs 12 to 24 V. Connect it to
   a network port of the wall PC that is used for nothing else (a USB network adapter is
   fine), directly or through a small switch.
2. **Address.** The sensor sends its data to one fixed address and port. At this site the
   sensor is 192.168.10.150 and sends to 192.168.10.67, port 2368: give the PC's sensor port
   the address 192.168.10.67 by hand (IPv4, subnet mask 255.255.255.0, no gateway). A new
   unit comes as 10.10.10.101 sending to 10.10.10.100. The maker's program PavoView shows and
   changes this.
3. **Firewall.** Windows must let the data in. If the Node.js question of Windows Firewall
   was ever dismissed or cancelled, Windows has added **block rules** without saying so, and
   a block rule wins over any allow rule. Run these once in a command prompt started as
   administrator:

       netsh advfirewall firewall delete rule name="Node.js JavaScript Runtime"
       netsh advfirewall firewall add rule name="Christmas game (Node.js)" dir=in action=allow program="C:\Program Files\nodejs\node.exe" enable=yes profile=any

   The first line removes the block rules; without it the second changes nothing. The second
   lets `node.exe` receive the sensor (UDP port 2368) and the phones that open the remote
   and the sensor page (TCP port 8080), on every network.
4. **One program at a time.** Only one program can listen on port 2368. Close PavoView and
   the Python tools before starting the server.
5. **Sensor settings.** Leave the sensor at 30 sweeps a second, the working mode on Normal.
   The sensor page shows "Sweeps: 31 a second (good)", about 540 points each. Vendor tools
   may change the speed (their ROS driver sets 15) or leave the sensor sending to another
   port until it is switched off and on.
6. **Power.** Balls are not keyboard or mouse input: with Windows' own settings the display
   is switched off after a few minutes and the PC goes to sleep in the middle of an event.
   Set both to "Never" while plugged in (Settings, System, Power), or as administrator:

       powercfg /change monitor-timeout-ac 0
       powercfg /change standby-timeout-ac 0

   Switch the screen saver off and pause Windows Update for the event. The game also asks
   the browser to keep the display on, but not every browser grants that.
7. **A phone on the Wi-Fi.** The remote and the sensor page can be used from a phone on the
   same network as the PC. Many office and guest networks keep their devices apart (the phone
   then cannot open the pages although the firewall is open: so it is at this site). Ways
   round it: switch on the phone's hotspot and join the PC's Wi-Fi to it (the sensor stays on
   its cable), or use a small router of your own. Or use no phone at all, as below.

The server only listens. It never sends anything to the sensor.

## Starting

On the wall PC, double-click `start.bat`. It starts the server with the sensor, waits for
it, and opens Edge full screen (kiosk mode) on the game with sound allowed; Chrome where it
is installed. Put a shortcut to it in the Windows Startup folder. The display must be set
to 2000 x 800, Windows scaling 100 %.

- **Alt+F4** on the wall closes the browser. Closing the server window stops the game.
- **Starting it a second time does no harm.** While the server runs, `start.bat` starts no
  second one; it opens the wall browser again if that was closed, and does nothing at all
  while the game is still showing. (A second game page would play and count on its own. If
  one is opened by hand all the same, the sensor page and the remote say "the game is open 2
  times".)
- Edge in kiosk mode keeps nothing when it closes. The game settings and prize images are
  therefore kept by the server (`uploads/game-settings.json`), whether they were changed on
  the remote or on the wall's own panel (key O). The day's statistics are not kept.
- Edge's kiosk window has no tabs and no address bar, and F11 does nothing in it.

By hand, the wall browser takes a profile folder of its own, or the browser hands the
address to a copy that is already running and the kiosk and sound options are lost:

    node server.js --lidar
    start "" msedge --kiosk http://localhost:8080 --edge-kiosk-type=fullscreen --autoplay-policy=no-user-gesture-required --no-first-run --user-data-dir="%LOCALAPPDATA%\ChristmasStarChallenge\browser"

Options other than `nosensor` replace start.bat's default `--lidar`, so include it:
`start.bat --lidar --lidar-port 2369`. `node server.js --lidar 192.168.10.67` listens on
that one network port only. Without `--lidar` the server runs as it did before there was a
sensor, and says so in its window when a sensor option was given without it.

**The picture must fill the wall, and always the same way.** The calibration holds for the
picture exactly as the browser shows it.

- Full screen means the kiosk window of `start.bat` (2000 x 800) or, in a normal Edge window,
  **F11** (on this wall 2000 x 799; the software treats the two as the same).
- In a normal window with tabs and an address bar the picture is shrunk and has black bars
  left and right (on this wall 1670 x 668 inside a 1992 x 668 window). The wall, the sensor
  page and the remote say "not full screen", and a set-up is not started like that without
  being asked twice. A calibration made in such a window puts hits up to 40 cm beside the
  ball once the wall is full screen.
- The game's own "Full screen" button is switched off while the sensor is on: that kind of
  full screen ends whenever another tab or window comes to the front.
- Do not zoom the game (Ctrl and +, Ctrl and the mouse wheel). Zooming the sensor page in
  the same browser zooms the game too; the software knows that the picture stays the same
  and raises no alarm, but the pages are easier to keep apart in two windows.

## One PC, one screen, no phone

Everything can be done on the wall PC with its keyboard.

- **The six steps: on the wall itself.** With the game showing, press **Ctrl+Alt+S**. The
  wall shows the set-up page, and every screen lists its keys. No single key does this, so a
  stray key during a game cannot. (The operator panel, key O, has a button for it too.)

  | Screen | Keys |
  | --- | --- |
  | Menu | 1 measure the empty wall · 2 start the set-up · P the other target layout · T what you hold (ball, tube or bottle, fist) · + and - its thickness · 4 touch check · 5 throw test · 6 quiet check (1 minute) · G back to the game |
  | Targets | S skip this target · R redo (the one just taken, or the one before) · F finish with the targets so far · Esc twice: cancel |
  | Result | Enter accept and save · A twice: accept in spite of a red remark · 1 to 8 redo that target · Esc twice: cancel |
  | Touch check | Enter the mark is right, go on to the throw test · M menu · G game |
  | Throw test | digits and Enter: balls thrown · R count again · Q quiet check · M menu · G game |
  | Quiet check | Esc stop |

  A wireless keyboard at the wall saves the walking.
- **The settings: on the sensor page.** Press the Windows key, start Edge and open
  `http://localhost:8080/sensor`. That is an Edge of its own beside the kiosk window; switch
  between the two with Alt+Tab. Open only `/sensor` and `/remote` there, never the game a
  second time.
- **When the sensor cannot count balls** (offline, not set up yet, or the picture is not the
  size it was calibrated at), the game says so in one small line in its bottom left corner.
  Press Ctrl+Alt+S: the menu on the wall says why and what to do.
- **Games.** Start with Space on the game itself (N next player, E end, O panel). The remote
  (`http://localhost:8080/remote`) is for settings and prize images; a game started from it
  while the game is behind another window runs unseen, and the remote says so.

## Commissioning: six steps

Open the sensor page (phone, or a second window on the wall PC), or press Ctrl+Alt+S on the
wall. First enter in the settings: **Ball size** (9 cm), **Sensor beam distance from the
wall** (11 cm, measured), **What you hold on the targets** and its **size**. The sensor
cannot be moved, so also tape-measure where it is and enter "Sensor below the bottom edge"
and "Sensor from the left edge": the result is then checked against them.

**What to hold on the targets.** The sensor only sees what reaches its beam.

- The game ball works when it is at least 1.5 cm wider than the beam distance (13 cm or more
  here). A 9 or 12 cm ball does not: pressed on the wall it ends short of the beam, and the
  sensor would measure the hand behind it instead, 4 to 6 cm off, without any sign. The
  software refuses to start a set-up with it and says what to use.
- Use **a stiff tube or a bottle held end-on**: its end flat on the wall with the cross in
  its middle, the tube pointing straight out, your hand at its far end. Choose "A tube or
  bottle held end-on" and enter its thickness.
- **Thickness: 6 cm or more** (7 to 10 cm is comfortable). The sensor needs two of its beams
  on the tube, and at the far targets they are almost 3 cm apart. A 4 cm tube is refused: in
  the simulator it could not be taken at some targets at all. Length: 14 cm or more, so that
  it reaches through the beam.
- **Hold it square.** The sensor measures the tube where it crosses the beam, 11 cm from the
  wall: 10 degrees off square is 2 cm of error. Lean it the same way on every target and
  everything shifts; lean it differently on the upper and lower row and the rows seem closer
  together. Look along the tube.
- Enter the real thickness. A 7 cm tube entered as 4 cm shifts the picture by about 2 cm.

The steps:

1. **Measure the empty wall.** Start it, step back from the wall within 3 seconds and wait 3
   more. Nothing may touch the wall, and **no ball may lie on the floor at its foot**.
2. **Mark the targets.** The wall shows eight numbered rings, one at a time. Hold the tube
   end-on on the ring (or press the ball on it, where the ball reaches the beam), hold still
   for a second until the ring is full, take it away. "Targets within easy reach" stays below
   1.8 m above the floor; "Targets over the whole wall" goes up to 2.2 m. Keep your other
   hand, your feet and your legs out of the 11 cm in front of the wall: the sensor looks
   along the wall from the floor, and a leg between it and the ring hides the ring.
   When a target is not taken, the wall and the sensor page say why: nothing seen there; too
   thin (with the width the sensor measured); not the size that was entered; too wide (a hand
   or arm in the beam); seen only now and then; something in between; something lying at the
   foot of the wall; not where the wall width puts the ring.
3. **Check the result and save.** Wall and sensor page show how far each target is off, the
   average error, and the measured wall width (it should read 5.00 m, give or take a few
   centimetres). It also says where it found the sensor, for example "0.37 m below the bottom
   edge, 2.51 m from the left", and compares that with the tape measure if it was entered.
   Redo any target marked red. Accept saves; cancel keeps the earlier calibration. In the
   simulator this takes about 36 seconds for eight targets and ends with the wall mapped to
   1 cm on average, 2 cm at the worst place.
4. **Check by touch.** The wall shows a gold mark under whatever reaches the beam. Hold the
   tube on the wall in all four corners, the middle and just above the sensor: the mark must
   sit under it everywhere. A 9 cm ball held on the wall shows **no mark** of its own (a mark
   a few centimetres beside it is the hand that holds it); that is as it should be.
   To measure the beam distance: bring a ball slowly towards the wall and stop when a mark
   first appears; the gap between ball and wall is the beam distance at that spot. Do it
   near the sensor and at both top corners. They should agree within about 2 cm.
5. **Throw test.** Throw at least 20 balls, better 100, from where players stand, half of
   them as hard as guests will. Each ball that is seen leaves a numbered mark on the wall
   where it was seen. Type the number thrown to get the percentage, and compare it with the
   table under "What the fixed mounting means". This is the test that decides which ball to
   buy.
6. **Quiet check.** Everybody off the stage, loudspeakers playing, people walking past as
   they will during the event. Run it for 15 minutes or more from the sensor page (the key on
   the wall runs one minute). The result must be zero false hits.

Then go back to the game. Before the first public day, also throw a dozen balls at the
sensor's guard on purpose and watch that no star bursts.

## Every day

1. Switch on the wall and the sensor, then double-click `start.bat` (or let Windows start it).
2. On the remote, the line under the stars must read "Ball sensor: working".
3. Clear the carpet at the foot of the wall, by the sensor above all.
4. Throw one ball at a star in a game. It should burst where the ball lands.
5. If a loudspeaker, a stand or decoration near the wall was moved since yesterday, do
   step 1 again (one key, six seconds). No new calibration is needed for that.

The calibration, the empty-wall measurement and the settings are kept in the folder
`lidar-data` next to the server and are loaded at every start.

Staff picking up balls between games do no harm: the game ignores hits while no game is
running. A hand or arm that touches the wall during a game counts as one hit. If games are
set to start by a throw at the start star, a hand on that star starts one.

## Troubleshooting

| What you see | What to do |
| --- | --- |
| "Ball sensor: offline" on the remote, "Sensor offline" on the sensor page | In this order: power and both ends of the cable; the firewall block rules (the two lines above); another program on port 2368 (PavoView, Python tools); the PC's sensor port has the address the sensor sends to (192.168.10.67 here); switch the sensor off and on. The sensor page lists the same points. |
| "Sensor offline: its network port is taken" on the sensor page; "Another program on this PC is using the sensor's network port" on the wall and in the server window | PavoView or a Python sensor tool is still open, or the server was started twice. Close the other program; the server tries again every 3 seconds and carries on by itself. |
| "Sweeps" below about 28 a second | The sensor's speed was changed. Set it back to 30 with PavoView, close PavoView, measure the empty wall again. |
| A target is not taken during the set-up | Read the hint on the wall: it says what the sensor sees there. Most often the tube is too thin or its thickness is entered wrong, a hand or a leg is in the beam, or something lies at the foot of the wall. |
| The set-up will not start: "does not reach the sensor beam" or "too thin" | The game ball is not at least 1.5 cm wider than the beam distance, or the tube is under 6 cm. Hold a thicker tube or a bottle end-on, and set it under "What you hold on the targets" (key T on the wall). |
| "The wall browser is not full screen" | The game is in a normal window. Press F11 in it, or close it and use start.bat. Then calibrate. |
| Red banner "The wall picture changed size" | The banner says which of the two sizes is the full-screen one and what to do. If it was calibrated in a normal window: go full screen and do steps 1 to 3 again; restarting the browser cannot help. |
| Every hit lands beside the ball by the same amount, no banner | The tube was held off square the same way each time, its thickness is entered wrong, or the sensor was moved. Enter the taped sensor position and calibrate again: the result then says how far it is off. |
| Hits are right on one side and off on the other | The sensor was knocked or has turned. Tighten the mount, calibrate again. |
| Balls are missed everywhere, hard throws most | With 9 cm balls and the beam at 11 cm that is expected (see the table). Bigger or softer balls. |
| Balls are missed in one area | "Something close to the sensor hides part of the wall": pick up the ball lying by the sensor. Otherwise something stands in the sensor's view (the touch check shades such areas red), or the beam leans away from the wall there. |
| Stars burst with nobody throwing | Run the quiet check; the red marks show where. Something near the wall was moved: step 1 again. Near a side edge: lower "Extra room past the left/right edge". Elsewhere: raise "Sensitivity" from 4 cm to 6 cm. |
| "Something is touching the wall" | A ball, a hand or an object is resting against the picture. Hits close to it are ignored until it is gone. |
| "The area around the wall no longer looks the way it did" | Step 1 again. If it comes back, the sensor or its bracket is loose. |
| "When the empty wall was measured, something stood in the sensor's view" | A ball or a foot was at the foot of the wall during step 1. Clear the floor and do step 1 again. |
| "The game is open 2 times on the wall PC" | Close the extra tab or window: every copy plays and counts on its own. |
| A button or key does nothing: "No answer from the game server" | The server window was closed, or more than six pages of the game are open in one browser: close the extra tabs. |
| The wall does not switch to the set-up page | The game is not open on the wall PC, or it is in a background tab: the sensor page shows which under "Wall screen". |
| The wall's menu says "Calibrate again" in red | The picture is not the size it had when the sensor was calibrated (the sensor page shows the same as a red banner). The line under it says whether to press F11 or to do the set-up again. |
| "... could not be saved on the wall PC" | Windows refused to replace the file for a moment (a virus scanner). Change the setting or accept the result again. Whatever was written last is picked up at the next start, and the sensor page says so. |
| The server window says "NO RECORDING: file not found" | The path after `--replay` is wrong. start.bat changes into its own folder first: give the full path. |
| No win music | The wall browser was started without the sound option. Close it (Alt+F4) and start it again with `start.bat`. |
| The burst feels late | The sensor page shows the server's own reaction time (a few thousandths of a second). The rest is the browser and the LED processor: switch off any frame delay or image processing in the processor. |

## Recording real throws and replaying them

Real throws are the only real evidence. Record them from the first day.

- On the sensor page, "Record for support" saves 30 seconds or 2 minutes of everything the
  sensor sends to `lidar-data/recordings/<date>-<time>-<sensor address>.pavo` on the wall PC
  (about 8 MB a minute). Date and time are the PC's own clock; the address is the sensor's,
  with underscores for dots: `20261211-143000-192_168_10_150.pavo`. Throw while it records,
  and note what was thrown.
- To replay, stop the server and start it on the file, under the address of the sensor that
  made it, so that its calibration and empty-wall measurement apply:

      node server.js --replay lidar-data/recordings/<file>.pavo --replay-as <sensor address>

  Give the sensor's address with dots, as the sensor page shows it after "Sensor"
  (`--replay-as 192.168.10.150`), not the PC's address and not with the underscores of the
  file name: otherwise no calibration matches.

  The recording runs in real time and repeats; add `--replay-once` to play it once. The
  hits go to the game and the sensor page exactly as live ones do.
- To try other settings on a recording without touching the live set-up, copy the
  `lidar-data` folder and add `--lidar-data <the copy>`.
- The files have the format of the owner's Python PAVO tools, so their viewer plays them too.

Without any hardware, the simulator plays this site into a server started with `--lidar`:

    node tools/pavo-sim.js --to 127.0.0.1:2368 --scenario throws --sensor-below 0.37 --offset 0.11 --diameter 0.09

`--help` lists the rest.

## A second sensor

With 12 to 15 cm balls and the beam at its best distance one sensor is enough. With the beam
fixed at 11 cm and 9 cm balls, a second unit lifts ordinary throws from 69 % to 88 % in the
simulator (see the table above), which a 12 cm ball does more cheaply.

The server keeps each sensor apart by the address it sends from: give the second unit its
own address with PavoView, let both send to the wall PC on port 2368, mount it beside the
first, and run the six steps once; both are calibrated in the same pass and a ball seen by
either is one hit.

Open points, none of them tested: two units in the same plane can disturb each other (the
maker's manual says so), which the simulator does not model; the gain depends on how the
two rotors happen to stand to each other; and both sit in the firing line. Run a long quiet
check with both switched on before relying on it.

If one sensor at 30 sweeps a second turns out too slow for the balls that are wanted, the
other way is a faster sensor. The maker's PAVO2 family has a 100 Hz model, but it speaks a
different protocol that this software does not read yet.

## What is known and what is not

- **From the site (photos and what the owner reported):** where the sensor stands and that
  it cannot be moved, the 11 cm beam distance, the 9 cm balls, the addresses, 31 sweeps a
  second with about 540 points, the window sizes (1992 x 668 in a normal Edge window,
  2000 x 799 with F11), that a 4 cm tube got the set-up stuck and a 7 cm tube did not, that
  the phone cannot reach the PC, the firewall block rules, the server started twice.
- **From the maker's documents:** the packet format, 30 sweeps a second as the maximum, the
  10 cm minimum range, the factory addresses, the 52.6 mm laser height, the 1 degree
  tolerance of the fan.
- **From Microsoft's documentation, not tried:** what Edge's kiosk mode keeps and blocks,
  how Windows treats two programs on one port, the power settings.
- **From one real recording** (a touch screen, not this wall): the packet timing, 562
  directions per sweep at 0.48 degrees, range noise of about 3 mm up to 4 m.
- **From simulation only:** every detection rate, the ball recommendation, the false-hit
  counts, the calibration accuracy with a tube, the hidden-wall remark, the two-sensor gain.
- **Not known:** how real foam balls bounce and how fast guests throw them, how the sensor
  sees a ball's edge or a cardboard tube, how much the mount shakes, how the sensor behaves
  against the lit LED wall and the canopy, whether a direction that stops returning on the
  real unit could raise the hidden-wall remark without cause, and whether `start.bat` and
  the keys behave as intended on the venue's Windows PC with Edge.

`docs/detection-study.md` has the full tables for an adjustable mounting, the assumptions
behind them and the list of things to measure on site.
