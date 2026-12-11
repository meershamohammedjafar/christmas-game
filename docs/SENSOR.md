# The ball sensor

How to mount, connect, set up and look after the LiDAR that turns ball impacts into hits.

**Status: tested on a simulator only.** The software has run against a model of the sensor
and of this stage (`lidar/sim.js`), fed with real network packets, and against one recording
of a real PAVO unit looking at a small touch screen. It has never seen the real wall, a live
sensor at the venue, or a real ball. Treat every number below as a starting point and let
the throw test on site (step 5) decide.

## The site this is written for

- LED wall 5.0 m wide and 2.0 m tall, shown as exactly 2000 x 800 pixels (2.5 mm a pixel).
- Under the picture a black strip about 0.4 m tall, then the carpeted stage floor.
- A dark sloped canopy starts at the top edge of the picture, so nothing can be mounted above.
- A loudspeaker on a subwoofer at each side edge, just outside the picture.
- Players throw from the venue floor in front of the stage, about 3 m from the wall.
- The LEDs are exposed: **soft foam balls only.**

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

## Mounting

**Where.** On the black strip under the picture, in the middle of the wall's width, with the
sensor's window 15 to 20 cm below the bottom edge of the picture, front mark pointing up.

- It has to be below, because the canopy leaves no room above.
- It has to be at least 15 cm from the picture, because the sensor measures nothing nearer
  than 10 cm, and a ball right in front of it hides a wide wedge of the wall.
- It sits above the stage floor, so balls lying on the floor are under the sensor and under
  the picture: they hide nothing and are never taken for hits.
- From there the farthest picture corners are 3.3 m away and the beams are 2.8 cm apart, so
  a 12 cm ball gets at least three beams anywhere on the wall.

**The beam's distance from the wall** is the one measurement that decides how many balls
are seen. It belongs at about three quarters of the ball's diameter, measured from the face
of the LEDs (not from the strip, if the two are not flush):

| Ball | Beam distance from the LED face |
| --- | --- |
| 12 cm | 9.5 cm |
| 15 cm | 11.5 cm |

Why: a ball is in the fan from the moment its front reaches it until its back leaves on the
rebound. The further out the fan, the longer that lasts and the more often a sweep falls
into it. But once the fan is nearly a full ball diameter out, a ball on the wall barely
reaches it, and detection drops by 5 to 12 points within one centimetre. Too close costs a
few points per centimetre. **If in doubt, closer to the wall.**

The fan must also be parallel to the wall. Over the 2.2 m from the sensor to the top edge,
a quarter of a degree of lean is 1 cm. A bracket with a tilt adjustment is needed. According
to the maker's data sheet the laser leaves 52.6 mm above the sensor's base, and units differ
by up to 1 degree in the direction of the fan, so do not trust the bracket's geometry:
measure (commissioning step 4 says how).

**Guard.** The sensor is in the firing line. Fit a rigid cover that takes hits from the
front and leaves the sensor's view upwards and sideways free, and fix it to the strip, not
to the sensor or its bracket: a ball that hits the bracket shakes the sensor, and a shaken
sensor sees the surroundings move. Nothing of the guard may stand in the fan above the
sensor's own height.

**Around the wall.** The loudspeakers stay where they are; the sensor learns them as part
of the empty scene. Whenever they, a stand or a decoration near the wall are moved, measure
the empty wall again (step 1). Nothing may reach in front of the picture itself: it would
hide the wall behind it from the sensor. The dark canopy may or may not reflect; either is
fine.

## Balls

From the simulation study (`docs/detection-study.md`), share of throws that become hits
with one sensor, each ball with the beam at its best distance:

| Ball | 5 m/s | 10 m/s | 15 m/s | 20 m/s |
| --- | --- | --- | --- | --- |
| 7 cm | 99.6 % | 85.7 % | 68.4 % | 59.8 % |
| 10 cm | 100 % | 97.8 % | 84.4 % | 73.5 % |
| 12 cm | 99.8 % | 99.1 % | 91.6 % | 79.8 % |
| 15 cm | 99.3 % | 99.8 % | 97.4 % | 87.2 % |

- **12 cm is the smallest ball that gives reliable detection** with one sensor. Take 15 cm
  if hard throws must count as surely as gentle ones.
- Tennis-size balls (7 cm) are not reliable at any beam distance.
- Soft foam, light-coloured and matt (white, yellow, light colours). No black, dark, glossy
  or transparent balls: the sensor may not see them.
- The limit is time, not aim: the sweep comes round every 32 thousandths of a second and a
  fast ball is in the fan for less. A larger ball helps only because it lets the fan stand
  further from the wall.

Whatever is chosen, enter "Ball size" and the measured "Sensor beam distance from the wall"
in the settings on the sensor page.

## Network and Windows

1. **Cable.** The sensor has an Ethernet port (100 Mbit) and needs 12 to 24 V. Connect it to
   a network port of the wall PC that is used for nothing else (a USB network adapter is
   fine), directly or through a small switch.
2. **Address.** The sensor sends its data to one fixed address and port. The maker's
   documents give the factory setting as: sensor 10.10.10.101, sending to 10.10.10.100,
   port 2368. Give the PC's sensor port that address by hand (IPv4, subnet mask
   255.255.255.0, no gateway). A unit that was set up before may send somewhere else; the
   maker's program PavoView shows and changes this.
3. **Firewall.** Windows must let the data in. Either tick both "Private" and "Public" when
   Windows asks about Node.js on the first start, or run these once in a command prompt
   started as administrator:

       netsh advfirewall firewall delete rule name="Node.js JavaScript Runtime"
       netsh advfirewall firewall add rule name="Christmas game (Node.js)" dir=in action=allow program="C:\Program Files\nodejs\node.exe" enable=yes profile=any

   The first line removes the block rules Windows creates for Node.js when its question was
   dismissed or cancelled: a block rule wins over any allow rule, so without that line the
   second changes nothing. The second lets `node.exe` receive the sensor (UDP port 2368) and
   the phones that open the remote and the sensor page (TCP port 8080), on every network.
4. **One program at a time.** Only one program can listen on port 2368. Close PavoView and
   the Python tools before starting the server.
5. **Sensor settings.** Leave the sensor at 30 sweeps a second, the working mode on Normal.
   The sensor page shows "Sweeps: 31 a second (good)". Vendor tools may change the speed
   (their ROS driver sets 15) or leave the sensor sending to another port until it is
   switched off and on. The finer 0.24 degree setting made no difference in the study.

The server only listens. It never sends anything to the sensor.

## Starting

On the wall PC, double-click `start.bat`. It starts the server with the sensor, waits for
it, and opens Chrome, or Edge when Chrome is not installed, full screen (kiosk mode) on the game with sound allowed. Put a
shortcut to it in the Windows Startup folder. The display must be set to 2000 x 800.

Always start the wall browser with `start.bat`. By hand it takes a profile folder of its
own, or the browser hands the address to a copy that is already running and the kiosk and
sound options are lost (`chrome` and `msedge` are not known in a plain command prompt; give
the full path, or use `start ""` as here):

    node server.js --lidar
    start "" msedge --kiosk http://localhost:8080 --edge-kiosk-type=fullscreen --autoplay-policy=no-user-gesture-required --no-first-run --user-data-dir="%LOCALAPPDATA%\ChristmasStarChallenge\browser"

On the wall PC, open only `/sensor` and `/remote` in other windows, never a second
`http://localhost:8080` or `/calibrate` (use `/calibrate?stay=1` to look at the set-up page):
every game page counts as the wall, and a calibration accepted while a second one is open can
store that window's size.

Options other than `nosensor` replace start.bat's default `--lidar`, so include it:
`start.bat --lidar --lidar-port 2369`.

`node server.js --lidar 10.10.10.100` listens on that one network port only. Without
`--lidar` the server runs as it did before there was a sensor.

The server window prints the addresses for the phone: `/remote` for the operator and
`/sensor` for the technician. Both need the same Wi-Fi as the wall PC.

**Always start the wall browser the same way.** The calibration holds for the picture
exactly as the browser shows it. In another window size every hit lands beside the ball;
the sensor page and the remote then show a red warning.

## Commissioning: six steps

Open `http://<wall PC>:8080/sensor` on a phone and stand at the wall. The page walks through
the steps; the wall shows what to do, and switches between the game and the set-up page by
itself.

1. **Measure the empty wall.** Press the button, step back from the wall within 3 seconds
   and wait 3 more. Nothing may touch the wall. Balls on the floor do not matter.
2. **Mark the targets.** The wall shows eight numbered rings, one at a time. Press the play
   ball flat on the ring from behind with your palm, centre it on the cross, hold still for
   a second until the ring is full, take it away. "Targets within easy reach" stays below
   1.8 m above the floor; "Targets over the whole wall" goes up to 2.2 m, where the ball
   may need a short stick. Skip, redo and cancel are on the phone.
   **Use the ball, never a flat hand**: the sensor would see the forearm instead, the whole
   picture would shift by about 14 cm, and the result would still look good.
3. **Check the result and save.** Wall and phone show how far each target is off, the
   average error, and the measured wall width (it should read 5.00 m, give or take a few
   centimetres). It also says where it found the sensor, for example "0.19 m below the
   bottom edge, 2.51 m from the left": compare that with a tape measure. Redo any target
   marked red. Accept saves; cancel keeps the earlier calibration. In the simulator this
   takes about 35 seconds for eight targets and ends with an average error of 2 cm.
4. **Check by touch.** The wall shows a gold mark under whatever is in the fan. Press the
   ball on the wall in all four corners, the middle and just above the sensor: the mark
   must sit under the ball everywhere.
   Measure the beam distance here: bring the ball slowly towards the wall and stop when a
   mark first appears; the gap between ball and wall is the beam distance at that spot. Do
   it near the sensor and at both top corners. They should agree within about 2 cm and
   match the table above. Shim the bracket until they do, then repeat steps 1 to 3 and
   enter the distance in the settings.
5. **Throw test.** Throw at least 20 balls, better 100, from where players stand, half of
   them as hard as guests will. Each ball that is seen leaves a numbered mark on the wall
   where it was seen; check that the marks are where the balls hit. Type the number thrown
   into the phone to get the percentage, and compare it with the table under "Balls". This
   is the test that decides whether the ball is big enough.
6. **Quiet check.** Everybody off the stage, loudspeakers playing, people walking past as
   they will during the event. Run it for 15 minutes or more. The result must be zero false
   hits. The phone also says how far single readings of the empty scene strayed; that should
   stay below the "Sensitivity" setting (4 cm).

Then press "Show the game on the wall". Before the first public day, also throw a dozen
balls at the sensor's guard on purpose and watch that no star bursts.

## Every day

1. Switch on the wall and the sensor, then double-click `start.bat` (or let Windows start it).
2. On the remote, the line under the stars must read "Ball sensor: working".
3. Throw one ball at a star in a game. It should burst where the ball lands.
4. If a loudspeaker, a stand or decoration near the wall was moved since yesterday, do
   step 1 again (one button, six seconds). No new calibration is needed for that.

The calibration, the empty-wall measurement and the settings are kept in the folder
`lidar-data` next to the server and are loaded at every start.

Staff picking up balls between games do no harm: the game ignores hits while no game is
running. A hand or arm that touches the wall during a game counts as one hit; that cannot
be told from a ball in a single sweep. If games are set to start by a throw at the start
star, a hand on that star starts one.

## Troubleshooting

| What you see | What to do |
| --- | --- |
| "Ball sensor: offline" on the remote, "Sensor offline" on the sensor page | In this order: power and both ends of the cable; the firewall rule; another program on port 2368 (PavoView, Python tools); the PC's sensor port has the address the sensor sends to; switch the sensor off and on (vendor software can leave it sending elsewhere). The sensor page lists the same points. |
| "Sweeps" below about 28 a second | The sensor's speed was changed. Set it back to 30 with PavoView, close PavoView, measure the empty wall again. |
| Every hit lands beside the ball by the same amount | Red banner on the sensor page: the wall browser is not showing the picture at the calibrated size. Start it with `start.bat`. No banner: it was calibrated with a hand, or the sensor was moved. Calibrate again with the ball. |
| Hits are right on one side and off on the other | The sensor was knocked or has turned. Tighten the mount, calibrate again. |
| Balls are missed | Run the throw test and note where and which throws. Missed everywhere, mostly hard throws: the beam distance is wrong (step 4) or the ball is too small. Missed in one area: something stands in the sensor's view (the touch check shades such areas red), or the beam leans away from the wall there. Dark or glossy balls. |
| Stars burst with nobody throwing | Run the quiet check; the red marks show where. Something near the wall was moved: step 1 again. Near a side edge: lower "Extra room past the left/right edge". Elsewhere: raise "Sensitivity" from 4 cm to 6 cm. |
| "Something is touching the wall" | A ball, a hand or an object is resting against the picture. Hits close to it are ignored until it is gone. |
| "The area around the wall no longer looks the way it did" | Step 1 again. If it comes back, the sensor or its bracket is loose. |
| The wall does not switch to the set-up page | The game is not open on the wall PC, or its browser lost the server: the sensor page shows this under "Wall screen". Restart with `start.bat`. |
| No win music | The wall browser was started without the sound option. Close it (Alt+F4) and start it again with `start.bat`. |
| The burst feels late | The sensor page shows the server's own reaction time (a few thousandths of a second in the simulator). The rest is the browser and the LED processor: switch off any frame delay or image processing in the processor. |

## Recording real throws and replaying them

Real throws are the only real evidence. Record them from the first day.

- On the sensor page, "Record for support" saves 30 seconds or 2 minutes of everything the
  sensor sends to `lidar-data/recordings/<date>-<time>-<sensor address>.pavo` on the wall PC
  (about 8 MB a minute). The address in the file name has underscores for dots, for example
  `20261211-143000-192_168_10_67.pavo`. Throw while it records, and note what was thrown.
- To replay, stop the server and start it on the file, under the address of the sensor that
  made it, so that its calibration and empty-wall measurement apply:

      node server.js --replay lidar-data/recordings/<file>.pavo --replay-as <sensor address>

  Give the address with dots, as the sensor page shows it (`--replay-as 192.168.10.67`),
  not with the underscores of the file name: otherwise no calibration matches.

  The recording runs in real time and repeats; add `--replay-once` to play it once. The
  hits go to the game and the sensor page exactly as live ones do.
- To try other settings on a recording without touching the live set-up, copy the
  `lidar-data` folder and add `--lidar-data <the copy>`.
- The files have the format of the owner's Python PAVO tools, so their viewer plays them too.

Without any hardware, `node tools/pavo-sim.js --to 127.0.0.1:2368 --scenario throws` plays
the simulated stage into a server started with `--lidar`; `--help` lists the rest.

## A second sensor

Not needed for 12 to 15 cm balls at ordinary throwing speeds: in the study one sensor
caught 99.6 % of throws at 5 to 12 m/s. It helps where one sensor is weak. Over 5 to 20 m/s
a second unit lifted the 12 cm ball from 94.2 % to 98.6 % and the 7 cm ball from 78.8 % to
94 %.

The server already keeps each sensor apart by the address it sends from: give the second
unit its own address with PavoView, let both send to the wall PC on port 2368, mount it
beside the first under the bottom edge, and run the six steps once; both are calibrated in
the same pass and a ball seen by either is one hit.

Open points, none of them tested: two units in the same plane can disturb each other (the
maker's manual says so), which the simulator does not model; the gain depends on how the
two rotors happen to stand to each other; and both sit in the firing line. Run a long quiet
check with both switched on before relying on it.

If one sensor at 30 sweeps a second turns out too slow for the balls that are wanted, the
other way is a faster sensor. The maker's PAVO2 family has a 100 Hz model, but it speaks a
different protocol that this software does not read yet.

## What is known and what is not

- **From the maker's documents:** the packet format, 30 sweeps a second as the maximum, the
  10 cm minimum range, the factory addresses, the 52.6 mm laser height, the 1 degree
  tolerance of the fan.
- **From one real recording** (a touch screen, not this wall): the packet timing, 562
  directions per sweep at 0.48 degrees, range noise of about 3 mm up to 4 m.
- **From simulation only:** every detection rate, the beam distance rule, the ball
  recommendation, the false-hit counts, the calibration accuracy, the two-sensor gain.
- **Not known:** how real foam balls bounce and how fast guests throw them, how the sensor
  sees a ball's edge, how much a real mount shakes, how the sensor behaves against the lit
  LED wall, whether `start.bat` and the server run as intended on the venue's Windows PC.

`docs/detection-study.md` has the full tables, the assumptions behind them and the list of
things to measure on site.
