# First test on the wall PC

For the site as it is: a 5 m x 2 m LED wall (2000 x 800), the sensor fixed on the carpet at
the foot of the wall with its beam 11 cm in front of the LEDs, 9 cm balls, one Windows 11 PC
with Edge whose only screen is the wall, and no phone that can reach it.

The build before this one has been started on that PC and has received the sensor. This
build's changes have passed their automated tests and runs against a simulated sensor at the
site's measurements. **Its authors have not run it on Windows, with the real sensor or with
real balls.** `CHANGES.md` lists what is new.

## 1. Prepare the PC (once)

1. Install **Node.js** LTS from https://nodejs.org (version 18 or newer; version 26 passes
   the tests). Nothing else to install.
2. Unzip this folder anywhere. A path with spaces is fine. To update, unzip over the old
   folder or copy the folders `lidar-data` and `uploads` from it: they hold the calibration,
   the settings and the prize images, and this build reads them as they are.
3. Plug the PAVO sensor into the PC's Ethernet port. Set that network adapter to the static
   address **192.168.10.67**, mask 255.255.255.0 (the address the sensor, 192.168.10.150,
   sends to).
4. Close **PavoView** and any Python sensor tool. Only one program can listen to the sensor.
5. Set the output to the LED wall to exactly **2000 x 800**, Windows scaling 100 %.
6. Remove the firewall block and allow Node.js. Start, type `cmd`, **Run as administrator**:

       netsh advfirewall firewall delete rule name="Node.js JavaScript Runtime"
       netsh advfirewall firewall add rule name="Christmas game (Node.js)" dir=in action=allow program="C:\Program Files\nodejs\node.exe" enable=yes profile=any

   The first line removes the block rules that Windows adds without a word when its Node.js
   question is dismissed. A block rule wins over every allow rule, so without the first line
   the sensor stays "offline".
7. Keep the PC awake. Balls are not keyboard input, so Windows would switch the wall off
   after a few minutes. In the same window:

       powercfg /change monitor-timeout-ac 0
       powercfg /change standby-timeout-ac 0

   Switch the screen saver off and pause Windows Update for the event.

## 2. Start

Double-click **start.bat**. A small server window opens (minimised) and Edge opens full
screen on the wall. Alt+F4 on the wall closes the browser; closing the server window stops
the game.

Double-clicking start.bat again is safe: while the server runs it starts no second one. It
opens the wall browser again if that was closed, and does nothing while the game is showing.

**A phone is not needed.** The office Wi-Fi keeps the phone away from the PC (that is the
Wi-Fi, not the firewall). Either work on the wall PC as described below, or switch on the
phone's hotspot and join the PC's Wi-Fi to it. The server window lists the addresses to open
on the phone (`/remote` and `/sensor`) when it starts: close it and double-click start.bat
again after joining the hotspot.

**The picture must fill the wall.** Use the full-screen window that start.bat opens. If the
game ever runs in a normal Edge window, press **F11** in it. In a window with tabs and an
address bar the picture is shrunk and has black bars; the wall then says "The picture does
not fill this window", and a calibration made like that puts hits up to 40 cm beside the
ball later. Never open the game (`http://localhost:8080`) a second time: every copy plays
and counts on its own, and the pages say so when it happens.

## 3. The sensor as it is mounted

It cannot be moved, so the software is told what is there, and the ball is chosen to suit it.

- **Beam distance 11 cm.** A 9 cm ball on the wall ends 2 cm short of the beam. It is seen
  only in flight, for an instant on the way in and on the way out.
- **What to expect** (simulated, one sensor, beam at 11 cm):

  | Ball | gentle, 5 m/s | ordinary, 10 m/s | hard, 15 m/s |
  | --- | --- | --- | --- |
  | 9 cm | 100 % | 69 % | 58 % |
  | 12 cm | 100 % | 89 % | 79 % |
  | 14 or 15 cm | 100 % | 100 % | 97 % |

  With 9 cm balls about one ordinary throw in three is not seen, and no setting changes
  that. **Balls of 14 cm or more are the cure**; softer balls that bounce less also help.
- **The sensor is at floor level.** A ball lying on the carpet within about 30 cm of it hides
  part of the wall. The pages say "Something close to the sensor hides part of the wall"
  after about five seconds; pick the ball up. Keep the carpet by the sensor clear, and clear
  the whole foot of the wall before measuring the empty wall.
- Soft foam balls only, light-coloured and matt: the LEDs on this wall are exposed.
- A rigid guard in front of the sensor, fixed to the strip or the floor, not to the sensor.

## 4. Set-up from the wall's keyboard

With the game showing, press **Ctrl+Alt+S**. The wall shows the set-up page; every screen
lists its keys. **G** goes back to the game.

Before the first set-up, enter three things. They can all be set on the sensor page
(section 5); what you hold can also be set here with the keys T, + and -.

- **Ball size**: 9 cm. **Sensor beam distance from the wall**: 11 cm.
- **What you hold on the targets**: a tube or bottle held end-on, with its **thickness**.
  The 9 cm ball cannot be used for the set-up: it does not reach the beam, and the wall
  says so. Use a stiff tube or a bottle **6 cm thick or more** (7 to 10 cm is comfortable)
  and at least 14 cm long. A 4 cm tube is too thin for the far targets and is refused.

Then, from the menu:

1. **1: measure the empty wall.** Everybody off the stage for six seconds, no ball on the
   floor at the foot of the wall.
2. **2: mark the targets.** The wall shows eight numbered rings, one at a time. Hold the tube
   **end-on** on the ring: its end flat on the wall, the cross in its middle, the tube
   pointing straight out, your hand at its far end. Hold still until the ring is full, take
   it away, walk to the next. Keep your other hand, feet and legs away from the wall.
   Square matters: 10 degrees off is 2 cm. **S** skips a target, **R** takes one again.
   If a target is not taken, the wall says why (too thin, not the size entered, a hand in
   the beam, something lying at the foot of the wall).
3. **Enter: accept the result.** Aim for an average error of a few cm and a wall width close
   to 5.00 m. A digit takes that target again. A red result needs **A** twice; read its
   remark first.
4. **Touch check** (starts by itself). Hold the tube on the wall: a gold mark must sit under
   it, in the corners too. A 9 cm ball held on the wall shows no mark, or one a few cm off
   from the hand behind it; that is right. **Enter** goes on.
5. **Throw test.** Throw 20 balls or more, soft and hard, centre and corners. The wall
   counts the ones it saw and marks where. Type the number thrown and Enter for the
   percentage. **Q** goes on.
6. **Quiet check** (one minute from the keyboard). Nobody at the wall: the count must stay
   at zero. Then **G** for the game.

Start games with **Space** on the game (N next player, E end, O operator panel, M sound).
Settings made in the operator panel are kept by the server and come back after a restart.
Before guests arrive, switch off "Show operator buttons on the screen" in that panel: the
row of buttons leaves the picture, the keys go on working.

## 5. The sensor page and the remote on the same PC

For the settings, the plan view of what the sensor sees, recordings and a longer quiet
check: press the Windows key, start Edge and open `http://localhost:8080/sensor` (the
remote is `http://localhost:8080/remote`). That is a second Edge beside the full-screen one;
switch with **Alt+Tab**. The six steps can be run from this page as well, but the targets
appear on the wall, so on one screen the keyboard way of section 4 is the one that works.

Worth entering on the sensor page, under Settings: "Sensor below the bottom edge" and
"Sensor from the left edge", measured with a tape. The sensor is fixed, so a set-up that
puts it somewhere else is off, and the result then says by how much.

## 6. What to send back

On the sensor page, **Record 2 minutes** while you throw balls. The file is saved in
`lidar-data\recordings\` in this folder, named after the PC's date and time. Send that file,
the throw-test percentage, the ball size and how hard the throws were. A recording of real
throws is the only way to tune the detector for your wall.

## If something is wrong

| What you see | What to do |
| --- | --- |
| A line in the bottom left corner of the game that starts "Ball sensor" (offline, not set up yet, the picture is not the size it was calibrated at) | Balls are not counted, or land beside the stars. Press Ctrl+Alt+S: the wall says why and what to do. When all is well the corner is empty. |
| Sensor page says offline, 0 sweeps | PavoView or Python still open; the firewall block rules (the two lines in 1.6); adapter address is not 192.168.10.67; cable. |
| Server window says "Port 8080 is already in use" | Another program uses port 8080, or a server of an older build is still running. Close it, start again. (The window closes by itself after 30 seconds.) |
| "Sensor offline: its network port is taken" (sensor page), "Another program on this PC is using the sensor's network port" (wall, server window) | PavoView or a Python sensor tool holds the sensor port. Close it; the server keeps trying and carries on by itself. |
| Phone cannot open the pages | The Wi-Fi keeps devices apart. Use the phone's hotspot for the PC, or work on the PC (sections 4 and 5). |
| Ctrl+Alt+S does nothing | Click once on the game so that it has the keyboard. The server must run with the sensor (start.bat without "nosensor"). If the game page was already open before this build was unzipped, it is still the old page: press F5 on it, or close the browser and use start.bat. The operator panel (key O) has a button "Ball sensor set-up" as well. |
| The set-up will not start: "does not reach the sensor beam" | That is the 9 cm ball against the 11 cm beam. Press T until the wall says "you hold a tube or bottle", set its thickness with + and -, then 2. |
| A target will not fill its ring | Read the line on the wall. Too thin: a thicker tube. Wrong size: correct the thickness. Too wide: a hand or arm is in the beam, hold the tube at its far end. Something at the foot of the wall: clear the floor. |
| "The picture does not fill this window" | F11, or close the browser and use start.bat. |
| Hits land beside the ball | Press Ctrl+Alt+S. A red "Calibrate again" on the wall (the sensor page shows a red banner "picture changed size") means the picture is not the size it had when the sensor was calibrated; the line under it says what to do. Neither of them: the tube was not square, or its thickness is entered wrong: do the set-up again. |
| Throws are missed | With 9 cm balls that is expected for about a third of ordinary throws (section 3). Note the percentage and how hard the throws were, and record 2 minutes. |
| Throws are missed in one part of the wall | A ball is lying by the sensor: the pages say "Something close to the sensor hides part of the wall". |
| "The game is open 2 times" | Close the extra tab or window. |
| The wall goes black after a few minutes | Windows power settings (1.7). |
| No sound on the wall | Start the wall browser with start.bat (it allows sound without a click), check Sound is on (key M). |
