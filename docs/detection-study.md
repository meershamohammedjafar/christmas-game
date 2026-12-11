# Detection study

How well does the LiDAR bridge turn thrown balls into hits on the 5 m x 2 m wall, with the
sensor under the bottom edge? This page holds the numbers and what they mean for the ball,
the mounting and the question of a second sensor.

**Everything here is simulation.** No real sensor, wall or ball was involved. The sensor is
`lidar/sim.js`, a model of the venue built from the two photos and from one recording of a
real PAVO unit; where the model rests on assumptions, the list near the end says so. The
code under test is the real one: `lidar/bridge.js` receives the simulator's packets one by
one on a virtual clock, is calibrated through its own calibration session by a simulated
technician pressing a ball on the targets, and its hit messages are compared with the
simulator's ground truth. No transform is ever taken from the simulator's geometry.

## The site as found (added after commissioning began)

The study below assumes a mounting that can be adjusted: the scan plane at its best distance
for each ball. At the site the sensor turned out to be fixed, at floor level, with the plane
11 cm in front of the LED face, and the balls in use are 9 cm. Runs of the same code on the
simulator set to that geometry (sensor 0.35 to 0.37 m below the picture, plane at 11 cm,
1000 throws per cell, exact or tube calibration) gave:

| Ball | 5 m/s | 8 m/s | 10 m/s | 15 m/s | 20 m/s |
| --- | --- | --- | --- | --- | --- |
| 9 cm | 99.9 % | 80.1 % | 68.7 % | 57.5 % | 47.1 % |
| 12 cm | 99.9 % | 95.4 % | 88.9 % | 79.3 % | 68.2 % |
| 15 cm | 99.9 % | 100 % | 100 % | 97.1 % | 85.7 % |

These cells are not produced by `tools/detection-study.js`; `docs/SENSOR.md`, "What the
fixed mounting means", holds the rest (ball sizes in between, softer balls, a second sensor,
position error, balls lying on the carpet). `test/e2e.test.js` keeps two of the cells in
check. A second seed moved the 9 cm row by up to 3 points.

## Reproducing it

    node tools/detection-study.js --out docs/detection-study.md

rewrites the section "The numbers" below (between the `study:begin` and `study:end`
markers). It takes about 25 minutes on four cores; the same seed gives the same numbers.
`--quick` runs a tenth of the throws in two minutes, `--only table,offsets` runs single
parts, `--help` lists the rest. `npm test` runs a short version of the same thing as
`test/e2e.test.js`.

What a throw is in this study: a ball that first touches the wall at a random point of the
region, at the stated speed, 0 to 40 degrees off the wall's normal in a random direction,
bouncing off with 30 to 70 % of its speed after 4 to 15 ms on the wall, then falling to the
stage floor. Two balls a second. Staff collect the balls every 40 throws.

## What the numbers say

### In short

- **Ball.** 12 cm is the smallest ball that I would call reliable with one sensor: 99.8 % of
  throws at 5 m/s, 99.1 % at 10 m/s, 91.6 % at 15 m/s and 79.8 % at 20 m/s become hits. A
  15 cm ball does better on hard throws (97.4 % at 15 m/s, 87.2 % at 20 m/s). A 10 cm ball is
  fine for gentle throws only (97.8 % at 10 m/s, 84.4 % at 15 m/s). A 7 cm ball is not
  reliable with one sensor at any plane offset: 85.7 % at 10 m/s, 68.4 % at 15 m/s.
- **Plane offset.** The scan plane belongs about three quarters of a ball diameter from the
  wall face (0.78: 9.5 cm for a 12 cm ball, 11.5 cm for 15 cm), not at the 0.65 that the
  earlier estimate for the larger wall gave. Too close costs a few points per centimetre;
  too far is worse: from 0.87 diameters on the ball barely reaches the plane and 5 to 12
  points are gone within one centimetre.
- **Second sensor.** Not needed for 12 to 15 cm balls thrown at up to 12 m/s (99.6 % with
  one). It helps where one sensor is weak: hard throws and small balls. Over 5 to 20 m/s a
  second unit lifts the 12 cm ball from 94.2 % to 98.6 % and the 7 cm ball from 78.8 % to
  94 %.
- **Counted twice.** 4 times in 292,000 throws at up to 40 degrees off the normal (main
  table, offset sweep, whole-wall and sensor rows). Throws at 40 to 60 degrees and up to
  20 m/s: 1 in 100.
- **Hits without a ball on the picture.** None in an hour each of passers-by at the edges,
  stray readings, hard throws at the strip under the picture (one in four straight at the
  sensor), hard throws at the loudspeakers, balls lying on the stage floor, and a person
  walking along the wall. One in an hour of the strip scene with five times the assumed
  sensor shake. An arm reaching into the plane gives one hit per reach, by design.
- **Where and when.** The hit is 2 to 3 cm from the point of first contact at the median and
  within 11 cm for 95 % of throws. It leaves the bridge about 1 ms after the beam first
  touched the ball, which is typically 5 ms after the ball touched the wall (from 14 ms
  before to 22 ms after).
- **Calibration.** Eight targets, 36 seconds of the technician's time. With the play ball
  as the probe the map is right to 1 cm on average and 2 to 4 cm at its worst point. A flat
  hand puts it 14 cm off while the review shows green: never calibrate with a flat hand.

### 1. Time is the limit, not resolution

The beam comes round every 32.3 ms. A ball is in the scan plane for roughly
`offset x (1 + 1 / restitution) / normal speed + time on the wall`: a 12 cm ball at 15 m/s
with the plane at 9.5 cm, bouncing off at half speed after 10 ms, is in the plane for 29 ms.
The chance that the beam passes during that time is about 29 / 32.3 = 90 %; the study finds
91.6 %. Everything else follows from this:

- **The wall is uniform.** Above the sensor (0.2 to 1.1 m away), in the centre, in the top
  corners (3.3 m, beams 2.8 cm apart) and in the bottom corners (seen at a grazing angle
  along the bottom edge) the rates agree within 2 points for balls of 10 cm and more. The
  wall is small enough that a ball gets at least 3 beams everywhere. Only the 7 cm ball
  loses a little in the top corners (76.6 % against 78 to 80 % elsewhere).
- **Ball size does not help at a fixed offset.** With the plane at 5.5 cm all four balls
  score 78 to 79 %; at 8 cm the 10, 12 and 15 cm balls all score 88 to 89 %. A larger ball
  is better only because it allows the plane to stand further out.
- **The software is close to the ceiling.** Of the balls that at least one laser point came
  back from, 98.6 % become hits for the 12 cm ball at its best offset (97 % for 7 cm, 99 %
  for 15 cm). The rest were touched by a single beam, or by a cap smaller than a quarter of
  the ball, which the detector does not accept because a stray reading looks the same.
  What is missing to 100 % is balls the beam never touched: only a larger offset (and so a
  larger ball), a faster sensor or a second sensor can change that.

### 2. Plane offset: three quarters of the ball

The table "The plane offset, one centimetre at a time" has the detail. For every ball the
best offset is 2 to 4 cm less than its diameter, which is 0.71 to 0.86 diameters for the
7 cm ball and 0.73 to 0.83 for the others. I use 0.78 as the rule: 5.5, 8, 9.5 and 11.5 cm
for the four balls.

- One centimetre past the best offset the rate drops by 5 to 12 points for hard throws
  (12 cm ball: 90 % at 10 cm, 77.6 % at 11 cm). At that point a ball lying against the wall
  reaches less than 2 cm through the plane; a thrown one is seen only as it passes through
  on its way in and out.
- Towards the wall the loss is gentler: 2 to 7 points per centimetre for hard throws, 1 to
  2 for gentle ones.
- So **err towards the wall**. A plane that leans 0.5 degrees towards the wall at the top
  (7.6 cm there instead of 9.5) costs 1 to 2 points; the same lean away from it (11.4 cm at
  the top) costs 3 to 6. Over the 2.2 m from the sensor to the top edge, 1 cm is a quarter
  of a degree: the bracket needs an adjustment for this, and the offset should be checked
  at the top corners as well as near the sensor.
- A wrong setting matters less than a wrong plane. With the plane really at 6.5 cm while
  the settings say 9.5 cm, detection is what a 6.5 cm plane gives (83.8 %), no worse. The
  bridge now warns when the offset setting is outside 0.6 to 0.87 ball diameters.
- With the plane beyond the ball's diameter (the rows of the 7 cm ball at 8 cm and more) a
  thrown ball is still seen as it flies through, about 60 % of the time, but a ball held on
  the wall for calibration is not: those rows were calibrated with a larger ball.

How to check on site: in verify mode, press the play ball flat on the wall. It must show
as a marker everywhere on the wall, top corners included, and the width the bridge reports
for it (`widthM` in the `lidar.live` messages) should be about four fifths of the ball:
10 cm for a 12 cm ball.

### 3. Which ball

Detected, all four wall regions together, each ball with the plane at 0.78 diameters:

| Ball | Plane | 5 m/s | 10 m/s | 15 m/s | 20 m/s |
| --- | --- | --- | --- | --- | --- |
| 7 cm | 5.5 cm | 99.6 % | 85.7 % | 68.4 % | 59.8 % |
| 10 cm | 8 cm | 100 % | 97.8 % | 84.4 % | 73.5 % |
| 12 cm | 9.5 cm | 99.8 % | 99.1 % | 91.6 % | 79.8 % |
| 15 cm | 11.5 cm | 99.3 % | 99.8 % | 97.4 % | 87.2 % |

2000 throws per cell, so a cell is good to about 1.5 points.

My reading: **12 cm is the smallest ball that still gives reliable detection**, on the
understanding that reliable means "a throw at up to 10 m/s is counted 99 times in 100, and
a hard one 9 times in 10". If hard throws must count as surely as gentle ones, take 15 cm.
What decides between them is how fast people really throw at this wall from 3 m, which the
study cannot know. A light foam ball of 12 to 15 cm probably cannot be thrown at 20 m/s at
all and loses speed on the way; if so, the two right-hand columns are harsher than the
venue. That is a guess to be checked with the throw test, not a result.

A tennis-size ball (7 cm) works only with gentle throws or with two sensors.

### 4. One sensor or two

Whole wall, plane at 0.78 diameters, 500 throws per cell:

| Ball | One sensor, 5 to 12 m/s | Two, 5 to 12 m/s | One sensor, 5 to 20 m/s | Two, 5 to 20 m/s |
| --- | --- | --- | --- | --- |
| 7 cm | 92.6 % | 99.2 % | 78.8 % | 94 % |
| 10 cm | 98.8 % | 99.8 % | 90.6 % | 97.6 % |
| 12 cm | 99.6 % | 100 % | 94.2 % | 98.6 % |
| 15 cm | 99.6 % | 99.6 % | 97.8 % | 99.4 % |

The second unit sits beside the first under the bottom edge; either one seeing the ball is
a hit, and no ball was counted twice in these 8000 throws. Start with one sensor and a 12
or 15 cm ball. A second unit is worth its cost if the throw test on site shows hard throws
being missed, or if a ball smaller than 12 cm is wanted.

Three cautions. The gain depends on where the two rotors are relative to each other: half
a revolution apart they act like one sensor at twice the speed, in step they add nothing.
The study lets them drift through all positions; two real units will sit wherever they
happen to be, for minutes at a time. Two units sharing one plane may disturb each other;
that is not simulated. And both sit in the firing line.

### 5. One throw, one hit; no throw, no hit

**Counted twice.** A ball seen in two revolutions, or on its way in and again on its way
out, is one hit as long as the two sightings are less than 0.15 s and less than
`max(30 cm, 4 x plane offset)` apart. In 292,000 throws at 0 to 40 degrees that failed 4
times. It fails more often for hard throws from far to the side (40 to 60 degrees off the
normal, 5 to 20 m/s: 5 in 500), because such a ball travels more than 38 cm along the wall
between two revolutions. I left it so: a wider gate would merge two different balls that
land near each other more often than it would save a double count, and the second hit of a
double lands 40 cm along the ball's path, where it bursts something only if a star is there.

**Two balls close together** in time and place are one hit: that is the price of the rule
above. At three balls a second spread over the wall it costs less than 1 % (99.8 % and 95 %
against 99.6 % and 92.8 % at two a second: no loss that 500 throws can show). Several
players aiming at the same star at the same moment will see it more often.

**Hits without a ball on the picture**, one hour of virtual time per scene:

- People walking through the plane beyond the wall edges, 30 a minute: 0. With two stray
  single readings a second added (insects, dust, cross-talk): 0, also with the settings for
  a 7 cm ball.
- 1800 hard throws at the black strip under the picture, 450 of them straight at the
  sensor: 0. These balls are in the plane and seen; they are placed 12 cm or more below the
  picture and reported as outside it. The same with five times the assumed shake: 1 hit (the
  canopy near a top corner, read 8 cm short by a sensor turned more than a degree), with
  3840 scans dropped by the shake guard, which is two scans per throw.
- 1800 hard throws at the loudspeakers beside the picture: 0.
- Balls lying on the stage floor against the wall: 0. They are 0.4 m under the picture and
  under the sensor, so they hide nothing either.
- A person walking along the wall inside the plane, 180 times: 0.
- An arm reaching in and resting on the wall, 360 times: 360 hits, one per reach. A hand
  arriving at the wall cannot be told from a ball in one scan, and waiting for a second
  scan would cost every real ball that is seen only once (most of the fast ones). The held
  arm becomes an obstruction and never fires again. Staff collecting balls between games do
  no harm because the game ignores hits when no game is running; a hand on the wall during
  a game counts as a hit.

### 6. Where and when

- Position error against the point of first contact, 12 cm ball at 9.5 cm: median 2.2 cm
  and 95th percentile 6.4 cm for throws at 5 to 12 m/s; 2.7 cm and 11.3 cm over all speeds.
  It grows with the plane offset (the ball is seen further from the wall, on a slanted
  path) and with the angle of the throw: 6.8 cm median and 20.5 cm at the 95th percentile
  for throws at 40 to 60 degrees. With stars half a metre across this is enough; it would
  not be for small targets.
- A hit leaves the bridge 1.1 ms (median; 2.4 ms at the 95th percentile) after the laser
  shot that first touched the ball, because detection runs per packet. Run per revolution
  (`fastPath` off) that is 13 ms, with the same detection rate.
- Against the moment the ball touches the wall the hit comes between 14 ms early and 22 ms
  late (5th to 95th percentile, median 5 ms late): early when the ball is caught on its
  way in, late when the beam only comes by during the bounce.
- Not included: the network, the browser's next frame, the LED processor, and whatever the
  game adds before it shows the burst.

### 7. Calibration through the session

- Reach targets (two rows, 0.4 m and 1.4 m above the bottom edge) and full-wall targets
  give the same quality with a ball as the probe: 0.8 to 1.1 cm mean error over the wall,
  1.4 to 2.1 cm at the worst point on average, 3.9 cm in the worst of 100 runs. A ball on a
  stick is as good as a ball on the palm. So are the smaller play balls with the plane at
  their offset.
- Across the 618 calibrations done inside the throw cells (every ball and offset) the worst
  point of the wall was off by 2 cm at the median and 5.8 cm at most.
- Careless aim (4 cm per axis instead of 1.5) gives 5 cm at the worst point on average and
  9.8 cm in the worst run; the review marked 19 of those 20 runs amber or red.
- A plane tilted by half a degree and a canopy that returns nothing change nothing.
- A fist works (1 cm). A flat hand does not: the palm is thinner than the plane's distance
  from the wall, the sensor sees the forearm instead, the whole map shifts by 14 cm, and
  because every target shifts the same way the review still shows green.

## What the study changed in the detector

Each of these was a measured loss, fixed in `lidar/detect.js` and covered by a test.

1. **No ignore strip along the bottom edge** (it was the ball's diameter plus 5 cm). On this
   wall balls on the floor lie 0.4 m under the picture, and the strip threw away 7 % of all
   throws. It can be switched back on for a wall that reaches the floor.
2. **Size rule.** A cluster needed 40 % of the beams a whole ball would cover. A fast ball
   is often caught with only a cap in the plane; now two beams and a quarter of the ball's
   width are enough. About 1 % of the seen balls came back.
3. **Dark, unsteady background is not an edge.** Directions that return only now and then
   (the black canopy towards the corners) were treated like the edge of an object, with a
   20 cm margin, which hid balls in the top corners. They now keep the normal margin plus
   3 cm.
4. **Merge window 0.15 s instead of 0.25 s.** Two different balls landing near each other
   were merged into one hit more often than necessary. No double counts appeared in return,
   also not for lobs at 1.5 to 5 m/s.
5. **A knocked sensor.** With five times the assumed shake, the top corner of a loudspeaker
   moved across two beams and was reported as a hit on the picture's bottom corner (1 to 3
   times an hour in the strip scene). A narrow cluster that is no nearer than a surface the
   background shows within 2 degrees, across a range step, is now dropped. Cost: 5 balls in
   224,000.
6. **Advice on the plane offset** in the bridge's status changed from 0.65 to 0.78 ball
   diameters.

## Where the simulator may be wrong

- **The venue is read off two photos.** Strip height, speaker sizes and positions are good
  to about 10 cm. The canopy's reflectivity (4 %) is a guess; rows with a canopy that
  returns nothing, or barely, show no difference.
- **How a beam behaves when only part of it is on the ball** is an assumption. The "thin
  beam" and "edge returns lost" rows bracket it: 94.2 % and 91.2 % against 92.8 %.
- **The ball.** Bounce (30 to 70 % of the speed), time on the wall (4 to 15 ms) and how far
  it squashes are assumed, not measured for any real foam ball. A softer ball stays longer
  and is seen more often; a livelier one less.
- **Speeds.** Drawn evenly from the stated range. Nobody has measured what guests throw.
- **Shake.** 0.05 degrees for a 15 cm ball at 10 m/s far from the sensor, up to seven times
  that for a ball landing on it, decaying over 0.15 s. Invented numbers; the real mount
  decides. That is why there are rows with five times as much.
- **The sensor has no body.** A real unit, its bracket and a guard stand a few centimetres
  proud of the strip, and a ball hitting them bounces off there. In the simulator the ball
  reaches the wall face behind the sensor and covers it on the way. While working on this
  I changed one thing in the simulator that was plainly wrong: a ball containing the sensor
  used to be invisible; it now blocks every beam.
- **Loudspeakers do not stop balls.** A ball thrown at them flies on to the wall plane
  behind. That makes the "loudspeakers" scene harder than the venue, not easier.
- **Two sensors**: no cross-talk between them.
- **The recording** behind the noise figures is one unit at up to 4 m, indoors. Nothing is
  known about this unit against the LED wall's light or in a hall with haze.

One number in the earlier notes does not carry over: they put the best plane offset at 0.65
ball diameters. With this simulator and this wall it is 0.78. I see no error in either
calculation; the earlier one used a simpler ball and beam model and a top-mounted sensor on
a wall twice the size, and its own table shows the 15 cm ball doing better at 12 cm than at
10 cm.

## What to measure on site before trusting any of this

1. The plane offset near the sensor and at both top corners, with the play ball in verify
   mode (section 2).
2. A throw test of 100 balls, half gentle and half as hard as guests will throw, counted
   against the tables above. This is the test that decides between 12 and 15 cm.
3. A quiet check of 30 minutes with the venue open and the loudspeakers playing.
4. A dozen balls thrown at the sensor's guard on purpose, watching "disturbed scans" and
   the hit counter on the sensor page.
5. Whether the canopy returns at all (the plan view on the sensor page shows it).

## The numbers

<!-- study:begin -->
Generated by `node tools/detection-study.js` in 1589 s on 4 processes. Simulation only: no real sensor, wall or ball was involved.

### Calibration through the session

A simulated technician presses the probe on each of the eight targets (aim error 1.5 cm per axis unless stated, hand tremor 3 mm, a different sensor position, rotation and mirroring every run; plane at 10 cm unless stated). "Error on the wall" is the distance between where the accepted calibration puts a wall point and where it is, over a grid covering the whole wall.

| Targets | Probe | Completed | Time | Residual RMS shown (cm) | Error on the wall, mean (cm) | Worst point, mean over runs (cm) | Worst point, worst run (cm) | Measured width (m) | Review green / amber / red |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| reach | 15 cm ball on the palm | 20 of 20 | 36.1 s | 1.8 | 0.9 | 1.6 | 2.5 | 4.98 to 5.03 | 20 / 0 / 0 |
| full | 15 cm ball on the palm | 20 of 20 | 36.1 s | 1.7 | 0.8 | 1.4 | 2.7 | 4.98 to 5.03 | 20 / 0 / 0 |
| full | 15 cm ball on a stick | 20 of 20 | 36.1 s | 1.8 | 0.9 | 1.6 | 2.4 | 4.96 to 5.03 | 20 / 0 / 0 |
| reach | 10 cm ball, plane at 8 cm | 20 of 20 | 36.1 s | 2 | 1 | 2 | 3.9 | 4.99 to 5.05 | 18 / 2 / 0 |
| reach | 7 cm ball, plane at 5.5 cm | 20 of 20 | 36.2 s | 1.7 | 1.1 | 2.1 | 3 | 4.96 to 5.03 | 20 / 0 / 0 |
| reach | 15 cm ball, careless aim (4 cm) | 20 of 20 | 36.1 s | 4.8 | 2.7 | 5 | 9.8 | 4.94 to 5.09 | 1 / 15 / 4 |
| reach | 15 cm ball, plane tilted 0.5 deg | 20 of 20 | 36.2 s | 1.8 | 0.9 | 1.5 | 3 | 4.98 to 5.02 | 20 / 0 / 0 |
| reach | 15 cm ball, canopy returns nothing | 20 of 20 | 36.1 s | 1.7 | 1 | 1.7 | 3.8 | 4.98 to 5.05 | 20 / 0 / 0 |
| reach | fist | 20 of 20 | 36 s | 2 | 1 | 1.9 | 3.1 | 4.98 to 5.04 | 20 / 0 / 0 |
| reach | flat hand | 20 of 20 | 36.6 s | 1.8 | 14 | 15.2 | 16.7 | 4.97 to 5.05 | 20 / 0 / 0 |

### Detection by ball, plane offset, wall region and speed

Each cell: 500 throws at one speed, 0 to 40 degrees off the wall's normal, restitution 0.3 to 0.7, 4 to 15 ms on the wall, two throws a second. Cells read **detected % (extra hits per 100 throws)**. With 500 throws a cell is good to about +-3 points at 90 %. The bridge was told the ball diameter and the plane offset of each row, and was calibrated with the play ball (with the next larger ball in the rows where a play ball held on the wall does not reach the plane). "Seen by the beam" is the share of balls from which at least one laser point came back at all: the ceiling for any software. Position error and timing are pooled over the four speeds.

**7 cm ball**

| Plane offset | Region | 5 m/s | 10 m/s | 15 m/s | 20 m/s | Seen by the beam % | Detected of those seen % | Position error cm, median / 95th | Hit after first contact ms, median / 95th |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 3 cm | above the sensor | 88.6 (0) | 62 (0) | 52.6 (0) | 43.8 (0) | 63.3 | 95 | 1.8 / 9.6 | 8 / 24 |
| 3 cm | centre | 90.6 (0) | 61 (0) | 51.2 (0) | 46.8 (0) | 63.7 | 96.5 | 1.7 / 7.9 | 7 / 21 |
| 3 cm | top corners | 90.2 (0) | 60.2 (0) | 53.2 (0) | 43.4 (0) | 66.6 | 92.7 | 2.3 / 8.4 | 7 / 20 |
| 3 cm | bottom corners | 93.4 (0) | 64.8 (0) | 51.2 (0) | 47 (0) | 66.7 | 96.2 | 2 / 7.9 | 7 / 20 |
| 5.5 cm | above the sensor | 99.8 (0) | 87 (0) | 68 (0) | 60.6 (0) | 79.7 | 97.8 | 2.1 / 9.8 | 8 / 21 |
| 5.5 cm | centre | 100 (0) | 86 (0) | 65.8 (0) | 61.2 (0) | 79 | 98.5 | 2.2 / 9.7 | 8 / 21 |
| 5.5 cm | top corners | 98.4 (0) | 81.4 (0) | 68.8 (0) | 57.6 (0) | 81.3 | 94.2 | 2.2 / 10 | 7 / 21 |
| 5.5 cm | bottom corners | 100 (0) | 88.4 (0) | 70.8 (0) | 59.8 (0) | 81.7 | 97.7 | 2.2 / 9.6 | 7 / 21 |
| 8 cm | above the sensor | 88.4 (0) | 57 (0) | 44.6 (0) | 36 (0) | 58.7 | 92.8 | 3.3 / 15.2 | 14 / 46 |
| 8 cm | centre | 89 (0) | 62.8 (0) | 49.8 (0) | 37.4 (0) | 62.1 | 94.4 | 3.2 / 14 | 14 / 41 |
| 8 cm | top corners | 92.6 (0) | 59 (0) | 47.2 (0) | 39.8 (0) | 66.4 | 89.8 | 3.3 / 13.2 | 12 / 40 |
| 8 cm | bottom corners | 93.6 (0) | 67.6 (0) | 51 (0) | 36 (0) | 65.8 | 94.4 | 3.1 / 12 | 10 / 39 |
| 9.5 cm | above the sensor | 95.4 (0) | 54.6 (0) | 45.6 (0) | 39 (0) | 60.3 | 93.9 | 3.7 / 16 | 18 / 44 |
| 9.5 cm | centre | 96.6 (0) | 56.4 (0) | 43.8 (0) | 37.2 (0) | 60.1 | 96.3 | 3.5 / 14.5 | 15 / 40 |
| 9.5 cm | top corners | 95.8 (0) | 55.2 (0) | 47.6 (0) | 35.4 (0) | 64.3 | 91.1 | 3.8 / 13.1 | 13 / 40 |
| 9.5 cm | bottom corners | 97.8 (0) | 61.2 (0) | 48.6 (0) | 40 (0) | 65.1 | 95.1 | 3.6 / 13.8 | 14 / 40 |
| 11.5 cm | above the sensor | 92.6 (0) | 54.8 (0) | 42 (0) | 32.2 (0) | 57.8 | 93.4 | 4.8 / 17.8 | 20 / 65 |
| 11.5 cm | centre | 95.6 (0) | 55.4 (0) | 40.8 (0) | 37.8 (0) | 58.7 | 96.6 | 4.9 / 17.3 | 18 / 61 |
| 11.5 cm | top corners | 95.8 (0) | 54 (0) | 41.8 (0) | 34.4 (0) | 61.7 | 91.6 | 4.5 / 15.3 | 18 / 57 |
| 11.5 cm | bottom corners | 97.6 (0) | 61.2 (0) | 47 (0) | 38.6 (0) | 65 | 94 | 4.5 / 14.7 | 17 / 57 |
| 13.5 cm | above the sensor | 87.8 (0) | 63 (0) | 36.6 (0) | 34 (0) | 58.2 | 92.1 | 5.7 / 19.3 | 22 / 69 |
| 13.5 cm | centre | 91 (0) | 61.2 (0) | 42.2 (0) | 33 (0) | 59.5 | 94.1 | 6.1 / 19.2 | 20 / 65 |
| 13.5 cm | top corners | 94.2 (0) | 67.6 (0) | 37.6 (0) | 31.2 (0) | 62.9 | 91.7 | 6 / 17.6 | 19 / 63 |
| 13.5 cm | bottom corners | 91.4 (0) | 68.6 (0) | 39.8 (0) | 32 (0.2) | 62.7 | 92.4 | 5.6 / 17.9 | 18 / 61 |
| 15 cm | above the sensor | 89 (0) | 64.2 (0) | 39 (0) | 32.6 (0) | 59.4 | 91.9 | 7 / 22.5 | 29 / 88 |
| 15 cm | centre | 94 (0) | 64.8 (0) | 40.8 (0) | 31.8 (0) | 59.7 | 95.7 | 6.7 / 22.4 | 25 / 82 |
| 15 cm | top corners | 94 (0) | 70 (0) | 38.8 (0) | 31.6 (0) | 65.1 | 90.1 | 6 / 18.9 | 22 / 65 |
| 15 cm | bottom corners | 95 (0) | 70.2 (0) | 44.8 (0) | 31 (0) | 65.4 | 92.1 | 6.1 / 18.8 | 21 / 64 |

**10 cm ball**

| Plane offset | Region | 5 m/s | 10 m/s | 15 m/s | 20 m/s | Seen by the beam % | Detected of those seen % | Position error cm, median / 95th | Hit after first contact ms, median / 95th |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 3 cm | above the sensor | 88 (0) | 63.6 (0) | 51 (0) | 45.6 (0) | 63.7 | 94.7 | 1.9 / 11 | 8 / 24 |
| 3 cm | centre | 90.8 (0) | 64.4 (0) | 52.2 (0) | 43 (0) | 64.2 | 96.7 | 1.8 / 8.5 | 7 / 20 |
| 3 cm | top corners | 91.2 (0) | 62.4 (0) | 52.6 (0) | 45.4 (0) | 67 | 94 | 2.1 / 8.7 | 8 / 20 |
| 3 cm | bottom corners | 94 (0) | 68.4 (0) | 52.4 (0) | 47.2 (0) | 67.6 | 97 | 2 / 7.7 | 7 / 20 |
| 5.5 cm | above the sensor | 99.6 (0) | 86.2 (0) | 68.6 (0) | 57.4 (0) | 78.9 | 97.3 | 1.9 / 10.2 | 8 / 22 |
| 5.5 cm | centre | 100 (0) | 84.4 (0) | 70.8 (0) | 61.2 (0) | 80.1 | 98.3 | 2 / 9.5 | 7 / 20 |
| 5.5 cm | top corners | 100 (0) | 87.8 (0) | 70.2 (0) | 58.2 (0) | 81.2 | 97.4 | 2.1 / 10 | 7 / 20 |
| 5.5 cm | bottom corners | 100 (0) | 90.2 (0) | 71.4 (0) | 60 (0) | 82 | 98.1 | 2.4 / 9.7 | 7 / 20 |
| 8 cm | above the sensor | 100 (0) | 97.4 (0) | 82.8 (0) | 72.6 (0) | 88.7 | 98.2 | 2.7 / 11.4 | 7 / 23 |
| 8 cm | centre | 100 (0) | 96.6 (0) | 83.4 (0) | 72.6 (0) | 88.9 | 98.7 | 2.3 / 10.5 | 6 / 22 |
| 8 cm | top corners | 100 (0) | 98 (0) | 84.8 (0) | 73.8 (0) | 90.6 | 98.5 | 2.5 / 10.5 | 6 / 21 |
| 8 cm | bottom corners | 99.8 (0) | 99 (0) | 86.4 (0) | 74.8 (0) | 91.2 | 98.7 | 2.5 / 10.6 | 6 / 21 |
| 9.5 cm | above the sensor | 97.8 (0) | 79.4 (0) | 66.2 (0) | 53.2 (0) | 77.4 | 93.5 | 3.1 / 14.3 | 10 / 40 |
| 9.5 cm | centre | 98.8 (0) | 83.4 (0) | 70.8 (0) | 55.4 (0) | 79 | 96.6 | 2.7 / 11.9 | 5 / 38 |
| 9.5 cm | top corners | 99.8 (0) | 84 (0) | 71.8 (0) | 58.8 (0) | 84.2 | 93.3 | 2.8 / 11.8 | 2 / 36 |
| 9.5 cm | bottom corners | 99.8 (0) | 86.4 (0) | 72.6 (0) | 61.8 (0) | 83.6 | 95.9 | 2.7 / 11.5 | 3 / 35 |
| 11.5 cm | above the sensor | 99 (0) | 70.6 (0) | 54.8 (0) | 45.2 (0) | 69.9 | 94.5 | 3.6 / 15.1 | 10 / 40 |
| 11.5 cm | centre | 99.4 (0) | 74.2 (0) | 61.4 (0) | 51.2 (0) | 73 | 97.5 | 3.6 / 14.9 | 10 / 39 |
| 11.5 cm | top corners | 100 (0) | 75.8 (0) | 61.2 (0) | 54.4 (0) | 75.4 | 96.6 | 4.2 / 15.1 | -1 / 37 |
| 11.5 cm | bottom corners | 99.8 (0) | 75.4 (0) | 66.8 (0) | 55.8 (0) | 76.9 | 96.9 | 3.4 / 13.6 | -1 / 37 |
| 13.5 cm | above the sensor | 97.6 (0) | 74.6 (0) | 48 (0) | 46 (0) | 68.9 | 94.3 | 4.3 / 16.3 | -1 / 59 |
| 13.5 cm | centre | 99 (0) | 72.6 (0) | 52.6 (0) | 50.2 (0) | 70.4 | 96.2 | 4.8 / 16.3 | 12 / 46 |
| 13.5 cm | top corners | 99.6 (0) | 78 (0) | 56.8 (0) | 46.2 (0) | 72.8 | 96.4 | 4.9 / 16.7 | -3 / 42 |
| 13.5 cm | bottom corners | 99.4 (0) | 79 (0) | 55.8 (0) | 49.6 (0) | 74.5 | 95.3 | 4.4 / 15.9 | -2 / 40 |
| 15 cm | above the sensor | 97 (0) | 77 (0) | 48.6 (0) | 44.6 (0) | 69.1 | 94.6 | 5.5 / 19.2 | 17 / 62 |
| 15 cm | centre | 99.2 (0) | 82.6 (0) | 51.6 (0) | 47.8 (0) | 71.1 | 98.2 | 5.1 / 18.2 | -2 / 59 |
| 15 cm | top corners | 99.8 (0) | 83.8 (0) | 55.2 (0) | 47 (0) | 74 | 96.6 | 5.2 / 16.2 | -4 / 58 |
| 15 cm | bottom corners | 98.8 (0) | 85.8 (0) | 52.8 (0) | 44.2 (0) | 73.3 | 96.1 | 4.8 / 17.1 | -4 / 50 |

**12 cm ball**

| Plane offset | Region | 5 m/s | 10 m/s | 15 m/s | 20 m/s | Seen by the beam % | Detected of those seen % | Position error cm, median / 95th | Hit after first contact ms, median / 95th |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 3 cm | above the sensor | 85.8 (0) | 62.6 (0) | 54.8 (0) | 44.4 (0) | 64.6 | 93.5 | 2 / 10.2 | 8 / 24 |
| 3 cm | centre | 89 (0) | 58.4 (0) | 46 (0) | 44.2 (0) | 61.4 | 95.8 | 2.2 / 8.7 | 8 / 21 |
| 3 cm | top corners | 94.8 (0) | 66 (0) | 52.6 (0) | 45 (0) | 68 | 95 | 2.2 / 7.7 | 7 / 20 |
| 3 cm | bottom corners | 93.8 (0) | 64.8 (0) | 52.8 (0) | 52.2 (0) | 67.8 | 97.2 | 2.4 / 8.4 | 8 / 20 |
| 5.5 cm | above the sensor | 99.8 (0) | 89.4 (0) | 64.4 (0) | 56.4 (0) | 78.9 | 96.1 | 2 / 11.5 | 9 / 23 |
| 5.5 cm | centre | 99.8 (0) | 86.8 (0) | 69.6 (0) | 58 (0) | 79.5 | 98.4 | 2.3 / 10.4 | 8 / 21 |
| 5.5 cm | top corners | 100 (0) | 89.2 (0) | 70 (0) | 60 (0) | 82.2 | 97.1 | 2.4 / 9.5 | 7 / 20 |
| 5.5 cm | bottom corners | 100 (0) | 88.8 (0) | 76.2 (0) | 60.4 (0) | 82.9 | 98.2 | 2.3 / 9.4 | 7 / 20 |
| 8 cm | above the sensor | 100 (0) | 96.6 (0) | 80.6 (0) | 70.4 (0) | 88.3 | 97.6 | 2.1 / 10.8 | 7 / 22 |
| 8 cm | centre | 99.8 (0) | 97 (0) | 84 (0) | 73.6 (0) | 89.6 | 98.4 | 2.3 / 11.7 | 6 / 21 |
| 8 cm | top corners | 100 (0) | 99.2 (0) | 84.2 (0) | 71.4 (0) | 89.6 | 98.9 | 2.5 / 10.9 | 6 / 21 |
| 8 cm | bottom corners | 99.8 (0) | 99.2 (0) | 83.6 (0) | 71.2 (0) | 89.8 | 98.6 | 2.3 / 10.1 | 6 / 21 |
| 9.5 cm | above the sensor | 99.6 (0) | 97.8 (0) | 90 (0) | 78 (0) | 92.8 | 97.7 | 2.7 / 11.7 | 6 / 23 |
| 9.5 cm | centre | 99.4 (0) | 99 (0) | 91.6 (0) | 78 (0) | 93 | 98.6 | 2.7 / 11.5 | 5 / 22 |
| 9.5 cm | top corners | 100 (0) | 100 (0) | 92.4 (0) | 80.8 (0) | 94 | 99.3 | 2.6 / 11.1 | 5 / 21 |
| 9.5 cm | bottom corners | 100 (0) | 99.4 (0) | 92.2 (0) | 82.4 (0) | 94.6 | 98.9 | 2.6 / 10.6 | 5 / 21 |
| 11.5 cm | above the sensor | 98.4 (0) | 86.4 (0) | 73.4 (0) | 56.8 (0) | 81.5 | 95.2 | 3.5 / 14.1 | 2 / 39 |
| 11.5 cm | centre | 99.6 (0) | 88.6 (0) | 76.2 (0) | 62.6 (0) | 83.2 | 97.7 | 3.1 / 13.3 | 1 / 37 |
| 11.5 cm | top corners | 100 (0) | 87.8 (0) | 76.2 (0) | 67.8 (0) | 86.3 | 96.1 | 3.1 / 13.1 | 0 / 35 |
| 11.5 cm | bottom corners | 100 (0) | 90.6 (0) | 78.8 (0) | 68.6 (0) | 87.2 | 96.9 | 3 / 12.8 | 1 / 36 |
| 13.5 cm | above the sensor | 97.8 (0) | 81.4 (0) | 64.2 (0) | 55.4 (0) | 78 | 94 | 3.9 / 16.8 | -1 / 41 |
| 13.5 cm | centre | 99.2 (0) | 82.2 (0) | 63.4 (0) | 54.2 (0) | 76.3 | 97.2 | 4 / 16.4 | -2 / 40 |
| 13.5 cm | top corners | 100 (0) | 83.2 (0) | 66.8 (0) | 57.4 (0) | 79.2 | 97 | 4.3 / 15.3 | -2 / 36 |
| 13.5 cm | bottom corners | 99.4 (0) | 86.6 (0) | 73.6 (0) | 60.4 (0) | 82.6 | 96.9 | 3.8 / 14.7 | -2 / 38 |
| 15 cm | above the sensor | 96.8 (0) | 82 (0) | 59.4 (0) | 51.4 (0) | 75.2 | 94.5 | 4.4 / 18.2 | -2 / 45 |
| 15 cm | centre | 98 (0) | 83.6 (0) | 62.2 (0) | 53.2 (0) | 76.1 | 96.5 | 4.3 / 17.9 | -3 / 43 |
| 15 cm | top corners | 100 (0) | 85.2 (0) | 65.2 (0) | 56 (0) | 79.3 | 96.6 | 4.4 / 16.6 | -4 / 40 |
| 15 cm | bottom corners | 99.6 (0) | 83.2 (0) | 67.4 (0) | 61.2 (0) | 80.3 | 96.9 | 4.4 / 16.8 | -4 / 39 |

**15 cm ball**

| Plane offset | Region | 5 m/s | 10 m/s | 15 m/s | 20 m/s | Seen by the beam % | Detected of those seen % | Position error cm, median / 95th | Hit after first contact ms, median / 95th |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 3 cm | above the sensor | 89 (0) | 57.2 (0) | 53 (0) | 40.4 (0) | 62.8 | 93.2 | 2.3 / 9.8 | 9 / 23 |
| 3 cm | centre | 88.4 (0) | 56.6 (0) | 54.8 (0) | 41.8 (0) | 62.8 | 95 | 2.1 / 9 | 7 / 21 |
| 3 cm | top corners | 95.6 (0) | 63.4 (0) | 53.4 (0) | 48.6 (0) | 67.5 | 96.7 | 2.4 / 8.7 | 7 / 20 |
| 3 cm | bottom corners | 92.2 (0) | 62.2 (0) | 49.4 (0) | 49.6 (0) | 67.3 | 94.2 | 2.4 / 8.9 | 7 / 21 |
| 5.5 cm | above the sensor | 99.8 (0) | 82.6 (0) | 67.2 (0) | 57.2 (0) | 78.3 | 96.3 | 2.1 / 11.4 | 8 / 22 |
| 5.5 cm | centre | 100 (0) | 84.2 (0) | 66.2 (0) | 62.6 (0) | 79.5 | 97.5 | 2.1 / 10.6 | 7 / 21 |
| 5.5 cm | top corners | 100 (0) | 88.4 (0) | 73.2 (0) | 58.4 (0) | 81.3 | 98.5 | 2.6 / 9.5 | 7 / 20 |
| 5.5 cm | bottom corners | 99.6 (0) | 89.6 (0) | 74 (0) | 62.6 (0) | 83.5 | 97.6 | 2.5 / 9 | 7 / 20 |
| 8 cm | above the sensor | 99.6 (0) | 96.8 (0) | 85.4 (0) | 68.2 (0) | 88.7 | 97.9 | 2 / 10.6 | 7 / 22 |
| 8 cm | centre | 99.6 (0) | 97.4 (0) | 85 (0) | 76.8 (0.2) | 91 | 98.4 | 2.3 / 11.5 | 7 / 22 |
| 8 cm | top corners | 100 (0) | 98.2 (0) | 87.2 (0) | 70 (0) | 89.7 | 99.1 | 2.5 / 10.8 | 6 / 21 |
| 8 cm | bottom corners | 99.8 (0) | 97.2 (0) | 87 (0) | 75.4 (0) | 91.7 | 98 | 2.6 / 11.1 | 6 / 21 |
| 9.5 cm | above the sensor | 99.6 (0) | 99 (0) | 91.6 (0) | 77.6 (0) | 93.3 | 98 | 2.2 / 11.1 | 6 / 22 |
| 9.5 cm | centre | 99.6 (0) | 99.6 (0) | 92.4 (0) | 77.4 (0) | 92.9 | 99.1 | 2.4 / 11.3 | 5 / 21 |
| 9.5 cm | top corners | 100 (0) | 99.8 (0) | 92.6 (0) | 80.6 (0) | 94.3 | 98.9 | 2.7 / 11.1 | 4 / 21 |
| 9.5 cm | bottom corners | 100 (0) | 100 (0) | 92.8 (0) | 80 (0) | 94.4 | 98.8 | 2.8 / 10.7 | 4 / 21 |
| 11.5 cm | above the sensor | 97.8 (0) | 99.4 (0) | 96.8 (0) | 86.4 (0) | 96.5 | 98.3 | 3 / 11.7 | 4 / 22 |
| 11.5 cm | centre | 99.2 (0) | 99.8 (0) | 95.2 (0) | 88 (0) | 96.3 | 99.2 | 2.8 / 10.9 | 4 / 21 |
| 11.5 cm | top corners | 100 (0) | 100 (0) | 99.2 (0) | 88 (0) | 97.3 | 99.5 | 2.7 / 10.7 | 2 / 20 |
| 11.5 cm | bottom corners | 100 (0) | 99.8 (0) | 98.2 (0) | 86.2 (0) | 96.9 | 99.2 | 2.8 / 11.6 | 3 / 21 |
| 13.5 cm | above the sensor | 97.6 (0) | 89 (0) | 82 (0) | 74.8 (0) | 88.8 | 95.7 | 3.4 / 14.2 | 1 / 36 |
| 13.5 cm | centre | 98.4 (0) | 94 (0) | 85.8 (0) | 76 (0) | 90.9 | 97 | 3.3 / 13.7 | 0 / 24 |
| 13.5 cm | top corners | 100 (0) | 96.2 (0) | 87.2 (0) | 81 (0) | 93.6 | 97.3 | 4.1 / 12.6 | 0 / 22 |
| 13.5 cm | bottom corners | 99.8 (0) | 96.4 (0) | 87.4 (0) | 79.2 (0) | 93.7 | 96.8 | 3.4 / 12.5 | 0 / 23 |
| 15 cm | above the sensor | 97.4 (0) | 89.6 (0) | 76.6 (0) | 70.2 (0) | 86.2 | 95.2 | 4 / 16.1 | -1 / 40 |
| 15 cm | centre | 98.6 (0) | 90.8 (0) | 77.2 (0) | 69.2 (0) | 86 | 96.9 | 3.7 / 15.5 | -2 / 38 |
| 15 cm | top corners | 100 (0) | 91.8 (0) | 82.6 (0) | 71 (0) | 88.1 | 98.1 | 3.7 / 14.6 | -2 / 37 |
| 15 cm | bottom corners | 99.8 (0) | 92.6 (0) | 79.2 (0) | 66.8 (0) | 87.7 | 96.5 | 3.9 / 15.1 | -3 / 37 |

### The main table folded up: ball against plane offset

All four regions together (2000 throws per speed, 8000 per cell of the "all speeds" column). Cells read **detected % (extra hits per 100 throws)**. The offset in bold is 0.78 ball diameters, the rule of thumb this study arrives at.

| Ball | Plane offset | 5 m/s | 10 m/s | 15 m/s | 20 m/s | All speeds | Seen by the beam % | Position error cm, median / 95th |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 7 cm | 3 cm | 90.7 (0) | 62 (0) | 52.1 (0) | 45.3 (0) | 62.5 (0) | 65 | 2 / 8.4 |
| 7 cm | **5.5 cm** | 99.6 (0) | 85.7 (0) | 68.4 (0) | 59.8 (0) | **78.4 (0)** | 80.4 | 2.2 / 9.7 |
| 7 cm | 8 cm | 90.9 (0) | 61.6 (0) | 48.2 (0) | 37.3 (0) | 59.5 (0) | 63.2 | 3.2 / 13.4 |
| 7 cm | 9.5 cm | 96.4 (0) | 56.9 (0) | 46.4 (0) | 37.9 (0) | 59.4 (0) | 62.4 | 3.6 / 14.3 |
| 7 cm | 11.5 cm | 95.4 (0) | 56.4 (0) | 42.9 (0) | 35.8 (0) | 57.6 (0) | 60.8 | 4.7 / 16.2 |
| 7 cm | 13.5 cm | 91.1 (0) | 65.1 (0) | 39.1 (0) | 32.6 (0.1) | 57 (0) | 60.8 | 5.8 / 18.4 |
| 7 cm | 15 cm | 93 (0) | 67.3 (0) | 40.9 (0) | 31.8 (0) | 58.2 (0) | 62.4 | 6.4 / 20.4 |
| 10 cm | 3 cm | 91 (0) | 64.7 (0) | 52.1 (0) | 45.3 (0) | 63.3 (0) | 65.6 | 1.9 / 8.7 |
| 10 cm | 5.5 cm | 99.9 (0) | 87.2 (0) | 70.3 (0) | 59.2 (0) | 79.1 (0) | 80.5 | 2.1 / 9.8 |
| 10 cm | **8 cm** | 100 (0) | 97.8 (0) | 84.4 (0) | 73.5 (0) | **88.9 (0)** | 89.8 | 2.5 / 10.7 |
| 10 cm | 9.5 cm | 99.1 (0) | 83.3 (0) | 70.4 (0) | 57.3 (0) | 77.5 (0) | 81 | 2.8 / 12.2 |
| 10 cm | 11.5 cm | 99.6 (0) | 74 (0) | 61.1 (0) | 51.7 (0) | 71.6 (0) | 73.8 | 3.7 / 14.6 |
| 10 cm | 13.5 cm | 98.9 (0) | 76.1 (0) | 53.3 (0) | 48 (0) | 69.1 (0) | 71.6 | 4.6 / 16.3 |
| 10 cm | 15 cm | 98.7 (0) | 82.3 (0) | 52.1 (0) | 45.9 (0) | 69.7 (0) | 71.8 | 5.2 / 17.7 |
| 12 cm | 3 cm | 90.9 (0) | 63 (0) | 51.6 (0) | 46.5 (0) | 63 (0) | 65.4 | 2.2 / 8.7 |
| 12 cm | 5.5 cm | 99.9 (0) | 88.6 (0) | 70.1 (0) | 58.7 (0) | 79.3 (0) | 80.9 | 2.3 / 10.2 |
| 12 cm | 8 cm | 99.9 (0) | 98 (0) | 83.1 (0) | 71.7 (0) | 88.2 (0) | 89.3 | 2.3 / 10.8 |
| 12 cm | **9.5 cm** | 99.8 (0) | 99.1 (0) | 91.6 (0) | 79.8 (0) | **92.5 (0)** | 93.6 | 2.7 / 11.3 |
| 12 cm | 11.5 cm | 99.5 (0) | 88.4 (0) | 76.2 (0) | 64 (0) | 82 (0) | 84.5 | 3.2 / 13.3 |
| 12 cm | 13.5 cm | 99.1 (0) | 83.4 (0) | 67 (0) | 56.9 (0) | 76.6 (0) | 79 | 4 / 15.9 |
| 12 cm | 15 cm | 98.6 (0) | 83.5 (0) | 63.6 (0) | 55.5 (0) | 75.3 (0) | 77.7 | 4.4 / 17.2 |
| 15 cm | 3 cm | 91.3 (0) | 59.9 (0) | 52.7 (0) | 45.1 (0) | 62.2 (0) | 65.1 | 2.3 / 9 |
| 15 cm | 5.5 cm | 99.9 (0) | 86.2 (0) | 70.2 (0) | 60.2 (0) | 79.1 (0) | 80.6 | 2.4 / 10 |
| 15 cm | 8 cm | 99.8 (0) | 97.4 (0) | 86.2 (0) | 72.6 (0.1) | 89 (0) | 90.3 | 2.3 / 11 |
| 15 cm | 9.5 cm | 99.8 (0) | 99.6 (0) | 92.4 (0) | 78.9 (0) | 92.7 (0) | 93.7 | 2.6 / 11.1 |
| 15 cm | **11.5 cm** | 99.3 (0) | 99.8 (0) | 97.4 (0) | 87.2 (0) | **95.9 (0)** | 96.7 | 2.8 / 11.2 |
| 15 cm | 13.5 cm | 99 (0) | 93.9 (0) | 85.6 (0) | 77.8 (0) | 89.1 (0) | 91.7 | 3.6 / 13.1 |
| 15 cm | 15 cm | 99 (0) | 91.2 (0) | 78.9 (0) | 69.3 (0) | 84.6 (0) | 87 | 3.8 / 15.4 |

### The plane offset, one centimetre at a time

Whole wall, 500 throws per cell. Columns: how far the plane is from the wall, given as the ball diameter minus so many centimetres ("D - 3": a 12 cm ball with the plane at 9 cm). Cells read **detected %** for throws at 5 to 12 m/s **/** at 12 to 20 m/s. The best cells of a row are within about 2 points of each other, which is what 500 throws can tell apart.

| Ball | D - 6 | D - 5 | D - 4 | D - 3 | D - 2 | D - 1 | D | D + 1 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 7 cm | 44.2 / 39.4 | 55.2 / 41.6 | 69.6 / 55.6 | 81.8 / 57.6 | 87.6 / 68 | 86.8 / 66.2 | 76.4 / 48.4 | 72.2 / 45.6 |
| 10 cm | 82.2 / 58.2 | 88.6 / 65.8 | 94.2 / 69 | 96.8 / 76.8 | 99 / 85.6 | 90.8 / 73.2 | 88 / 68.2 | 85.2 / 63.4 |
| 12 cm | 94.4 / 72.2 | 96.8 / 79 | 98.4 / 82.6 | 99.6 / 87.8 | 98.6 / 90 | 94.4 / 77.6 | 91 / 70.4 | 89 / 70 |
| 15 cm | 99.6 / 87.8 | 100 / 91.6 | 100 / 94.6 | 100 / 95.4 | 97.8 / 88 | 98 / 82.2 | 97.8 / 78.6 | 94.6 / 77 |

As a share of the ball diameter the best offsets are 7 cm: 0.71 to 0.86; 10 cm: 0.8 to 0.8; 12 cm: 0.75 to 0.83; 15 cm: 0.73 to 0.8 (cells within 3 points of the row's best sum).

### Whole wall, mixed speeds

500 throws per row, anywhere on the wall (2 % in from the edges), speeds drawn evenly from the range. "Bridge delay" is the time from the laser shot that first touched the ball to the hit leaving the bridge, on the virtual clock: it leaves out the network, the browser and the LED processor.

| Ball | Plane offset | Speeds | Detected % | Seen by the beam % | Detected of those seen % | Extra hits per 100 throws (same ball again + stray) | Position error cm, median / 95th / worst | Hit after first contact ms, 5th / median / 95th | Bridge delay ms, median / 95th |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 7 cm | 3 cm | 5 to 12 m/s | 68.8 | 71.8 | 95 | 0 (0 + 0) | 1.7 / 6.3 / 36.5 | -2 / 8 / 21 | 1 / 1.9 |
| 7 cm | 3 cm | 5 to 20 m/s | 62.2 | 64.8 | 94.8 | 0 (0 + 0) | 2.1 / 9.3 / 36.7 | -2 / 8 / 21 | 1 / 1.7 |
| 7 cm | 5.5 cm | 5 to 12 m/s | 90.4 | 92.6 | 97.6 | 0 (0 + 0) | 2.5 / 7.4 / 11.6 | -5 / 9 / 23 | 0.9 / 1.6 |
| 7 cm | 5.5 cm | 5 to 20 m/s | 77.8 | 80 | 97.3 | 0 (0 + 0) | 2.1 / 10.7 / 21.1 | -3 / 8 / 22 | 0.9 / 1.6 |
| 7 cm | 8 cm | 5 to 12 m/s | 72.8 | 77 | 94.5 | 0 (0 + 0) | 2.9 / 10.8 / 17.4 | -11 / 12 / 40 | 0.9 / 1.6 |
| 7 cm | 8 cm | 5 to 20 m/s | 59.4 | 61.6 | 96.1 | 0 (0 + 0) | 3.3 / 12.2 / 17.5 | -10 / 14 / 37 | 0.9 / 1.6 |
| 7 cm | 9.5 cm | 5 to 12 m/s | 70 | 73.4 | 94.8 | 0 (0 + 0) | 3.6 / 11.8 / 32.5 | -14 / 16 / 44 | 0.9 / 1.7 |
| 7 cm | 9.5 cm | 5 to 20 m/s | 59 | 61.4 | 95.8 | 0 (0 + 0) | 3.8 / 13 / 35.2 | -11 / 15 / 42 | 0.9 / 1.9 |
| 7 cm | 11.5 cm | 5 to 12 m/s | 74.4 | 77.8 | 95.6 | 0 (0 + 0) | 4.7 / 13.9 / 25.4 | -17 / 26 / 47 | 0.9 / 1.6 |
| 7 cm | 11.5 cm | 5 to 20 m/s | 56.2 | 59.6 | 93.6 | 0 (0 + 0) | 5.3 / 15.5 / 30.7 | -16 / 17 / 43 | 0.9 / 1.7 |
| 7 cm | 13.5 cm | 5 to 12 m/s | 73.6 | 77.4 | 94.1 | 0 (0 + 0) | 5.9 / 18.9 / 36.1 | -19 / 30 / 63 | 0.9 / 1.7 |
| 7 cm | 13.5 cm | 5 to 20 m/s | 60.2 | 62.8 | 94.3 | 0 (0 + 0) | 6 / 19.6 / 34.9 | -18 / 25 / 59 | 0.9 / 1.7 |
| 7 cm | 15 cm | 5 to 12 m/s | 73.6 | 79 | 92.9 | 0 (0 + 0) | 6.6 / 19.1 / 31.6 | -23 / 35 / 63 | 0.9 / 1.7 |
| 7 cm | 15 cm | 5 to 20 m/s | 56.2 | 59.2 | 94.6 | 0 (0 + 0) | 7.2 / 21.7 / 30.3 | -22 / 29 / 61 | 0.9 / 1.6 |
| 10 cm | 3 cm | 5 to 12 m/s | 71.2 | 72.6 | 97.8 | 0 (0 + 0) | 1.7 / 7.7 / 31.4 | -3 / 8 / 22 | 1 / 1.8 |
| 10 cm | 3 cm | 5 to 20 m/s | 59.8 | 61 | 97.7 | 0 (0 + 0) | 2.5 / 8.8 / 24.9 | -2 / 7 / 19 | 1 / 1.7 |
| 10 cm | 5.5 cm | 5 to 12 m/s | 91.6 | 92.8 | 98.5 | 0 (0 + 0) | 1.6 / 6.7 / 31.5 | -6 / 9 / 23 | 1 / 2 |
| 10 cm | 5.5 cm | 5 to 20 m/s | 75.6 | 76.6 | 98.4 | 0 (0 + 0) | 2.3 / 9.7 / 18 | -4 / 10 / 23 | 1 / 1.9 |
| 10 cm | 8 cm | 5 to 12 m/s | 99 | 99.4 | 99.6 | 0 (0 + 0) | 2.4 / 6.9 / 12 | -10 / 6 / 21 | 1 / 1.8 |
| 10 cm | 8 cm | 5 to 20 m/s | 90.2 | 90.6 | 99.6 | 0 (0 + 0) | 2.5 / 10 / 22.2 | -7 / 8 / 21 | 1 / 1.8 |
| 10 cm | 9.5 cm | 5 to 12 m/s | 87.4 | 88.8 | 98.2 | 0 (0 + 0) | 2.7 / 9.1 / 25.8 | -14 / 2 / 38 | 1 / 1.7 |
| 10 cm | 9.5 cm | 5 to 20 m/s | 74.6 | 76.4 | 97.4 | 0 (0 + 0) | 2.9 / 11.8 / 22.2 | -10 / 10 / 24 | 1 / 1.9 |
| 10 cm | 11.5 cm | 5 to 12 m/s | 84.6 | 86 | 98.1 | 0 (0 + 0) | 3.6 / 13.4 / 28.7 | -15 / -1 / 43 | 0.9 / 1.8 |
| 10 cm | 11.5 cm | 5 to 20 m/s | 70.2 | 72.6 | 96.4 | 0 (0 + 0) | 3.4 / 14.4 / 26.9 | -14 / 13 / 39 | 1 / 1.7 |
| 10 cm | 13.5 cm | 5 to 12 m/s | 87 | 88.4 | 98.4 | 0 (0 + 0) | 5 / 14.4 / 23.1 | -21 / -3 / 43 | 1 / 1.9 |
| 10 cm | 13.5 cm | 5 to 20 m/s | 70 | 72.2 | 97 | 0 (0 + 0) | 5.4 / 17.5 / 26 | -17 / 13 / 40 | 1 / 1.7 |
| 10 cm | 15 cm | 5 to 12 m/s | 89.8 | 90.6 | 98.7 | 0 (0 + 0) | 5 / 15.5 / 39.3 | -23 / -5 / 58 | 1 / 1.7 |
| 10 cm | 15 cm | 5 to 20 m/s | 66.8 | 68.8 | 96.5 | 0 (0 + 0) | 5.7 / 19.8 / 37 | -18 / 19 / 46 | 1 / 1.7 |
| 12 cm | 3 cm | 5 to 12 m/s | 68.2 | 70 | 96.6 | 0 (0 + 0) | 2.2 / 7.7 / 28 | -2 / 8 / 21 | 1 / 1.9 |
| 12 cm | 3 cm | 5 to 20 m/s | 58 | 60.8 | 95.1 | 0 (0 + 0) | 2 / 6.7 / 35.7 | -2 / 7 / 19 | 1 / 1.7 |
| 12 cm | 5.5 cm | 5 to 12 m/s | 91.4 | 92.2 | 99.1 | 0 (0 + 0) | 2.2 / 6.7 / 11.6 | -5 / 7 / 22 | 1.1 / 2.3 |
| 12 cm | 5.5 cm | 5 to 20 m/s | 80.8 | 82.8 | 97.6 | 0 (0 + 0) | 2.2 / 9.1 / 20.7 | -4 / 8 / 21 | 1.1 / 1.9 |
| 12 cm | 8 cm | 5 to 12 m/s | 98.8 | 99 | 99.8 | 0 (0 + 0) | 1.9 / 7 / 12.5 | -9 / 6 / 21 | 1.1 / 2.1 |
| 12 cm | 8 cm | 5 to 20 m/s | 91.2 | 91.6 | 99.6 | 0 (0 + 0) | 2.3 / 11.3 / 19.7 | -8 / 6 / 21 | 1.1 / 2.1 |
| 12 cm | 9.5 cm | 5 to 12 m/s | 99.4 | 99.4 | 100 | 0 (0 + 0) | 2.4 / 6.8 / 9.2 | -13 / 5 / 20 | 1 / 1.9 |
| 12 cm | 9.5 cm | 5 to 20 m/s | 94.4 | 95.4 | 99 | 0 (0 + 0) | 2.5 / 11.1 / 20.9 | -9 / 6 / 22 | 1 / 1.9 |
| 12 cm | 11.5 cm | 5 to 12 m/s | 94.2 | 95 | 99.2 | 0 (0 + 0) | 2.6 / 10.2 / 19.8 | -15 / -1 / 39 | 1 / 2 |
| 12 cm | 11.5 cm | 5 to 20 m/s | 79.2 | 82 | 96.6 | 0 (0 + 0) | 3.5 / 12.2 / 26.8 | -13 / 7 / 36 | 1 / 1.8 |
| 12 cm | 13.5 cm | 5 to 12 m/s | 89.6 | 90.8 | 98.5 | 0 (0 + 0) | 3.8 / 12.5 / 37.6 | -21 / -3 / 41 | 1.1 / 1.9 |
| 12 cm | 13.5 cm | 5 to 20 m/s | 77.2 | 78.4 | 98.5 | 0 (0 + 0) | 3.5 / 15.4 / 33.1 | -16 / -1 / 39 | 1 / 1.8 |
| 12 cm | 15 cm | 5 to 12 m/s | 88.6 | 91.2 | 96.9 | 0 (0 + 0) | 4.6 / 15.4 / 37.7 | -23 / -5 / 43 | 1 / 2 |
| 12 cm | 15 cm | 5 to 20 m/s | 76.2 | 77.6 | 97.7 | 0 (0 + 0) | 5.6 / 16 / 39 | -22 / 13 / 41 | 1.1 / 2.2 |
| 15 cm | 3 cm | 5 to 12 m/s | 67.6 | 70.6 | 95.8 | 0 (0 + 0) | 2.3 / 7.6 / 14.4 | -3 / 9 / 21 | 1.1 / 2 |
| 15 cm | 3 cm | 5 to 20 m/s | 61.2 | 63.4 | 95.6 | 0 (0 + 0) | 2.3 / 10.1 / 38.6 | -2 / 8 / 20 | 1.1 / 2.3 |
| 15 cm | 5.5 cm | 5 to 12 m/s | 90.2 | 92 | 97.8 | 0.2 (1 + 0) | 2.2 / 8 / 37 | -6 / 8 / 22 | 1.2 / 2.4 |
| 15 cm | 5.5 cm | 5 to 20 m/s | 75.8 | 78.6 | 96.2 | 0 (0 + 0) | 2.6 / 9.7 / 23.8 | -4 / 9 / 21 | 1.2 / 2.3 |
| 15 cm | 8 cm | 5 to 12 m/s | 98.4 | 98.6 | 99.8 | 0 (0 + 0) | 2.1 / 6.8 / 14.4 | -9 / 6 / 20 | 1.2 / 2.2 |
| 15 cm | 8 cm | 5 to 20 m/s | 86.4 | 88 | 98.2 | 0 (0 + 0) | 2.6 / 9.8 / 18.4 | -7 / 7 / 21 | 1.1 / 2.1 |
| 15 cm | 9.5 cm | 5 to 12 m/s | 100 | 100 | 100 | 0 (0 + 0) | 2.2 / 7.1 / 12.3 | -12 / 3 / 20 | 1.2 / 2.3 |
| 15 cm | 9.5 cm | 5 to 20 m/s | 94.8 | 95.8 | 99 | 0 (0 + 0) | 2.7 / 11.5 / 21.9 | -8 / 8 / 21 | 1.2 / 2.2 |
| 15 cm | 11.5 cm | 5 to 12 m/s | 100 | 100 | 100 | 0 (0 + 0) | 2.6 / 6.7 / 11.1 | -14 / 2 / 18 | 1.1 / 2.3 |
| 15 cm | 11.5 cm | 5 to 20 m/s | 97 | 97.2 | 99.8 | 0 (0 + 0) | 3 / 10.1 / 18.7 | -13 / 6 / 20 | 1.1 / 2.2 |
| 15 cm | 13.5 cm | 5 to 12 m/s | 96.4 | 97.4 | 99 | 0 (0 + 0) | 3.1 / 9.8 / 23 | -19 / -1 / 38 | 1.1 / 2.1 |
| 15 cm | 13.5 cm | 5 to 20 m/s | 88.4 | 90.6 | 97.1 | 0 (0 + 0) | 3.6 / 12 / 38 | -17 / 1 / 36 | 1.1 / 2.2 |
| 15 cm | 15 cm | 5 to 12 m/s | 97.4 | 98.4 | 99 | 0 (0 + 0) | 3.3 / 12.4 / 22.7 | -21 / -3 / 41 | 1.1 / 2 |
| 15 cm | 15 cm | 5 to 20 m/s | 85.4 | 87.4 | 97.7 | 0 (0 + 0) | 3.9 / 13.1 / 29.5 | -19 / -1 / 38 | 1.1 / 2.1 |

### One sensor or two

The second unit sits 30 cm beside the first under the bottom edge, at the same plane offset, turning 0.3 % faster so that the rows average over every phase relation between the two rotors; both were calibrated together in one session and their sightings merged by the bridge. Whole wall, 500 throws per row, each ball with the plane at 0.78 of its diameter. Cross-talk between two real units sharing a plane is not simulated.

| Ball | Plane offset | Sensors | Speeds | Detected % | Seen by the beam % | Detected of those seen % | Extra hits per 100 throws (same ball again + stray) | Position error cm, median / 95th / worst | Hit after first contact ms, 5th / median / 95th | Bridge delay ms, median / 95th |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 7 cm | 5.5 cm | 1 | 5 to 12 m/s | 92.6 | 93.6 | 98.9 | 0 (0 + 0) | 2 / 6.9 / 11.1 | -6 / 7 / 21 | 0.9 / 1.5 |
| 7 cm | 5.5 cm | 1 | 5 to 20 m/s | 78.8 | 80.4 | 97.8 | 0 (0 + 0) | 1.9 / 8.6 / 17 | -4 / 7 / 22 | 0.9 / 1.6 |
| 7 cm | 5.5 cm | 2 | 5 to 12 m/s | 99.2 | 99.6 | 99.6 | 0 (0 + 0) | 1.6 / 5.3 / 11.1 | -8 / 2 / 17 | 0.9 / 1.5 |
| 7 cm | 5.5 cm | 2 | 5 to 20 m/s | 94 | 94.8 | 99.2 | 0 (0 + 0) | 1.8 / 7.4 / 14 | -5 / 4 / 17 | 1 / 1.7 |
| 10 cm | 8 cm | 1 | 5 to 12 m/s | 98.8 | 99.2 | 99.6 | 0 (0 + 0) | 2.3 / 6.7 / 11.6 | -9 / 6 / 21 | 1 / 1.8 |
| 10 cm | 8 cm | 1 | 5 to 20 m/s | 90.6 | 91.2 | 99.3 | 0 (0 + 0) | 2.5 / 10.2 / 17 | -9 / 7 / 21 | 1 / 1.9 |
| 10 cm | 8 cm | 2 | 5 to 12 m/s | 99.8 | 100 | 99.8 | 0 (0 + 0) | 1.6 / 5.2 / 11.2 | -11 / 0 / 15 | 1 / 1.8 |
| 10 cm | 8 cm | 2 | 5 to 20 m/s | 97.6 | 98 | 99.6 | 0 (0 + 0) | 2.1 / 8.4 / 21.5 | -9 / 2 / 17 | 1 / 1.6 |
| 12 cm | 9.5 cm | 1 | 5 to 12 m/s | 99.6 | 99.8 | 99.8 | 0 (0 + 0) | 2.1 / 6.9 / 11.9 | -12 / 4 / 20 | 1 / 1.9 |
| 12 cm | 9.5 cm | 1 | 5 to 20 m/s | 94.2 | 95.2 | 98.9 | 0 (0 + 0) | 2.8 / 11.3 / 22.3 | -8 / 6 / 22 | 1.1 / 2.1 |
| 12 cm | 9.5 cm | 2 | 5 to 12 m/s | 100 | 100 | 100 | 0 (0 + 0) | 2 / 5.8 / 10.3 | -12 / -3 / 14 | 1.1 / 2 |
| 12 cm | 9.5 cm | 2 | 5 to 20 m/s | 98.6 | 98.8 | 99.8 | 0 (0 + 0) | 2.7 / 8.8 / 14.6 | -12 / 1 / 17 | 1 / 1.9 |
| 15 cm | 11.5 cm | 1 | 5 to 12 m/s | 99.6 | 100 | 99.6 | 0 (0 + 0) | 2.5 / 7.2 / 12 | -15 / 1 / 18 | 1.1 / 2.1 |
| 15 cm | 11.5 cm | 1 | 5 to 20 m/s | 97.8 | 98.2 | 99.6 | 0 (0 + 0) | 2.9 / 10.6 / 16.3 | -13 / 4 / 21 | 1.2 / 2.1 |
| 15 cm | 11.5 cm | 2 | 5 to 12 m/s | 99.6 | 100 | 99.6 | 0 (0 + 0) | 2.3 / 7.2 / 13.1 | -17 / -4 / 12 | 1.2 / 2 |
| 15 cm | 11.5 cm | 2 | 5 to 20 m/s | 99.4 | 99.4 | 100 | 0 (0 + 0) | 2.5 / 9.1 / 14.8 | -14 / 0 / 17 | 1.2 / 2.1 |

### What the result depends on

Reference: 12 cm ball, plane at 9.5 cm, one sensor, whole wall, 500 throws per row. One thing changed per row.

| Variant | Speeds | Detected % | Seen by the beam % | Detected of those seen % | Extra hits per 100 throws (same ball again + stray) | Position error cm, median / 95th / worst | Hit after first contact ms, 5th / median / 95th | Bridge delay ms, median / 95th |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| reference: 12 cm ball, plane at 9.5 cm | 5 to 12 m/s | 99.6 | 99.8 | 99.8 | 0 (0 + 0) | 2.2 / 6.4 / 10.3 | -12 / 3 / 19 | 1.1 / 1.8 |
| reference: 12 cm ball, plane at 9.5 cm | 5 to 20 m/s | 92.8 | 93.8 | 98.7 | 0 (0 + 0) | 2.6 / 9.7 / 31.4 | -8 / 6 / 22 | 1.1 / 1.8 |
| thin beam (simulator "ideal") | 5 to 12 m/s | 99.6 | 99.8 | 99.8 | 0 (0 + 0) | 2.4 / 7.1 / 11.3 | -10 / 4 / 21 | 1.1 / 1.8 |
| thin beam (simulator "ideal") | 5 to 20 m/s | 94.2 | 94.2 | 100 | 0 (0 + 0) | 2.6 / 10.8 / 19.2 | -10 / 6 / 22 | 1.1 / 2.1 |
| edge returns lost (simulator "pessimistic") | 5 to 12 m/s | 99.2 | 100 | 99.2 | 0 (0 + 0) | 2.4 / 6.7 / 13.1 | -13 / 3 / 21 | 1 / 2 |
| edge returns lost (simulator "pessimistic") | 5 to 20 m/s | 91.2 | 94.8 | 96.2 | 0 (0 + 0) | 2.5 / 10.6 / 17.1 | -8 / 7 / 22 | 1 / 1.9 |
| plane leaning 0.5 deg towards the wall at the top (7.6 cm there) | 5 to 12 m/s | 98.8 | 98.8 | 100 | 0 (0 + 0) | 2 / 6.9 / 14 | -10 / 6 / 20 | 1.1 / 2.2 |
| plane leaning 0.5 deg towards the wall at the top (7.6 cm there) | 5 to 20 m/s | 90.8 | 91.6 | 98.9 | 0 (0 + 0) | 2.4 / 9.5 / 35.3 | -7 / 7 / 21 | 1.1 / 1.8 |
| plane leaning 0.5 deg away from the wall at the top (11.4 cm there) | 5 to 12 m/s | 96.6 | 98.4 | 98.2 | 0 (0 + 0) | 2.6 / 8.5 / 18.2 | -14 / 1 / 36 | 1 / 1.9 |
| plane leaning 0.5 deg away from the wall at the top (11.4 cm there) | 5 to 20 m/s | 87.2 | 90.8 | 95.8 | 0 (0 + 0) | 2.9 / 11.4 / 35.6 | -11 / 3 / 24 | 1.1 / 1.9 |
| canopy returns nothing | 5 to 12 m/s | 99.6 | 99.8 | 99.8 | 0 (0 + 0) | 2.1 / 6.8 / 11.6 | -12 / 3 / 19 | 1 / 1.9 |
| canopy returns nothing | 5 to 20 m/s | 93.6 | 95.4 | 98.1 | 0 (0 + 0) | 3.1 / 10.2 / 23.3 | -9 / 8 / 22 | 1 / 1.8 |
| canopy barely returns (reflectivity 2 %) | 5 to 12 m/s | 98.8 | 99.2 | 99.6 | 0 (0 + 0) | 2.2 / 6.7 / 10.8 | -12 / 4 / 20 | 1.1 / 2.2 |
| canopy barely returns (reflectivity 2 %) | 5 to 20 m/s | 93.6 | 94.2 | 99.4 | 0 (0 + 0) | 2.8 / 10.7 / 15.3 | -9 / 6 / 21 | 1 / 2 |
| no loudspeakers at the edges | 5 to 12 m/s | 100 | 100 | 100 | 0 (0 + 0) | 2 / 6.6 / 11.7 | -11 / 5 / 19 | 1.1 / 2 |
| no loudspeakers at the edges | 5 to 20 m/s | 94.6 | 95 | 99.6 | 0 (0 + 0) | 2.5 / 10.3 / 18.8 | -8 / 6 / 22 | 1 / 1.9 |
| sensor set to 0.24 deg steps | 5 to 12 m/s | 99.2 | 100 | 99.2 | 0 (0 + 0) | 2.1 / 6.8 / 10.7 | -12 / 5 / 21 | 0.8 / 1.7 |
| sensor set to 0.24 deg steps | 5 to 20 m/s | 94.8 | 95.2 | 99.6 | 0 (0 + 0) | 2.6 / 10.4 / 20.2 | -10 / 5 / 21 | 0.8 / 1.5 |
| three balls a second | 5 to 12 m/s | 99.8 | 100 | 99.8 | 0 (0 + 0) | 2.2 / 6.5 / 13.3 | -12 / 4 / 20 | 1 / 1.9 |
| three balls a second | 5 to 20 m/s | 95 | 95.4 | 99.2 | 0 (0 + 0) | 2.7 / 10.5 / 34 | -9 / 7 / 22 | 1 / 1.8 |
| calibrated on the full-wall targets | 5 to 12 m/s | 100 | 100 | 100 | 0 (0 + 0) | 2.1 / 6.4 / 11.3 | -12 / 4 / 19 | 1 / 1.9 |
| calibrated on the full-wall targets | 5 to 20 m/s | 94.2 | 94.6 | 99.4 | 0 (0 + 0) | 2.9 / 10.8 / 29.1 | -10 / 6 / 21 | 1.1 / 2 |
| detection once per revolution (fastPath off) | 5 to 12 m/s | 99 | 99.4 | 99.6 | 0 (0 + 0) | 2.3 / 7 / 21.7 | -1 / 15 / 31 | 13.2 / 19.4 |
| detection once per revolution (fastPath off) | 5 to 20 m/s | 94 | 94.8 | 99.2 | 0 (0 + 0) | 2.9 / 12.1 / 19.1 | 1 / 19 / 36 | 12.6 / 19.3 |
| settings left at their defaults (15 cm ball, 10 cm offset) | 5 to 12 m/s | 99.8 | 99.8 | 100 | 0 (0 + 0) | 2.7 / 7.1 / 13.1 | -12 / 4 / 19 | 1 / 2 |
| settings left at their defaults (15 cm ball, 10 cm offset) | 5 to 20 m/s | 94.8 | 95.8 | 99 | 0 (0 + 0) | 3.2 / 10.6 / 21.5 | -8 / 6 / 22 | 1.1 / 2 |
| plane really at 6.5 cm, settings say 9.5 cm | 5 to 12 m/s | 95.4 | 97.2 | 98.1 | 0 (0 + 0) | 2.6 / 9.2 / 13.4 | -7 / 8 / 23 | 1.1 / 1.9 |
| plane really at 6.5 cm, settings say 9.5 cm | 5 to 20 m/s | 83.8 | 85.6 | 97.7 | 0 (0 + 0) | 2.6 / 9.7 / 19.7 | -5 / 8 / 22 | 1.1 / 1.9 |
| sensor shake five times the simulator default | 5 to 12 m/s | 99.8 | 99.8 | 100 | 0 (0 + 0) | 2.2 / 6.3 / 10.7 | -12 / 4 / 20 | 1 / 1.8 |
| sensor shake five times the simulator default | 5 to 20 m/s | 93.4 | 94.2 | 98.7 | 0 (0 + 0) | 2.7 / 11.2 / 29.5 | -9 / 7 / 21 | 1.1 / 1.8 |
| throws at 40 to 60 degrees off the normal | 5 to 12 m/s | 100 | 100 | 100 | 0 (0 + 0) | 4.9 / 12.1 / 17.4 | -19 / -1 / 15 | 1 / 1.9 |
| throws at 40 to 60 degrees off the normal | 5 to 20 m/s | 98.8 | 99 | 99.8 | 1 (5 + 0) | 6.8 / 20.5 / 27.7 | -17 / 3 / 21 | 1.1 / 2 |
| the first assumed wall: 10 m x 4 m, sensor above the top edge | 5 to 12 m/s | 96.6 | 99.2 | 97.4 | 0 (0 + 0) | 2.1 / 7.2 / 12.6 | -12 / 4 / 20 | 0.8 / 1.3 |
| the first assumed wall: 10 m x 4 m, sensor above the top edge | 5 to 20 m/s | 87 | 92.4 | 93.9 | 0 (0 + 0) | 3.1 / 11.5 / 32.2 | -11 / 5 / 20 | 0.8 / 1.4 |

### Hits when nobody throws at the picture

12 cm ball settings with the plane at 9.5 cm unless the row says otherwise (7 cm ball: plane at 5.5 cm), one sensor, 1 h of virtual time per row (about 111600 scans). People walk past the wall edges in every row.

| Scene | Hits | Hits per hour | Events | Scans dropped by the shake guard |
| --- | --- | --- | --- | --- |
| People walking past the wall edges, 30 a minute | 0 | 0 | - | 0 |
| The same, plus 2 stray single readings a second | 0 | 0 | - | 0 |
| Hard throws at the strip under the picture every 2 s, one in four straight at the sensor | 0 | 0 | 1800 (0 hits each) | 0 |
| The same with five times the shake | 1 | 1 | 1800 (0.001 hits each) | 3840 |
| Hard throws at the loudspeakers beside the picture every 2 s | 0 | 0 | 1800 (0 hits each) | 0 |
| Balls lying on the stage floor against the wall, a new one every minute | 0 | 0 | 60 (0 hits each) | 0 |
| An arm reaching in every 10 s (fist, flat hand, ball in hand) | 360 | 360 | 360 (1 hits each) | 0 |
| A person walking along the wall inside the plane every 20 s | 0 | 0 | 180 (0 hits each) | 0 |
| 7 cm ball settings: people walking past the wall edges | 0 | 0 | - | 0 |
| 7 cm ball settings: plus 2 stray single readings a second | 0 | 0 | - | 0 |
| 7 cm ball settings: hard throws at the strip under the picture | 0 | 0 | 1800 (0 hits each) | 0 |
<!-- study:end -->
