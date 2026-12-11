# First test on the wall PC

This is a first test build. It has passed its automated tests and a full run against a
simulated sensor. It has **not** yet been run with the real sensor, the real wall or real balls.

## 1. Before you start (once)

1. Install **Node.js** LTS from https://nodejs.org (version 18 or newer). Nothing else to install.
2. Unzip this folder anywhere, for example `C:\christmas-game`.
3. Plug the PAVO sensor into the PC's Ethernet port. Set that network adapter to the static
   address **192.168.10.67**, mask 255.255.255.0 (the address the sensor already sends to).
4. Close **PavoView** and any Python sensor tool. Only one program can listen to the sensor.
5. Set the output to the LED wall to exactly **2000 x 800**, Windows scaling 100%.
6. Phone or iPad on the same Wi-Fi as the PC.
7. Open the firewall for Node.js once. Start, type `cmd`, **Run as administrator**, then:

       netsh advfirewall firewall delete rule name="Node.js JavaScript Runtime"
       netsh advfirewall firewall add rule name="Christmas game (Node.js)" dir=in action=allow program="C:\Program Files\nodejs\node.exe" enable=yes profile=any

   The first line removes the block Windows adds if its Node.js pop-up was dismissed.

## 2. Start

Double-click **start.bat**. A small server window opens (minimised) and Edge opens full
screen on the wall (Chrome if it is installed). Press Alt+F4 on the wall to close the browser;
close the server window to stop the game. Do not start a second copy while one is running
(if you do, its window says the port is already in use and stops; the first copy keeps working). The first time, Windows Firewall asks about Node.js: tick **Private and Public** and
allow it. Without that the sensor data and the phone cannot reach the server.

The black window prints the addresses for your phone:

- `http://<pc-address>:8080/remote`  the game remote (start game, next player, prizes, settings)
- `http://<pc-address>:8080/sensor`  the ball sensor page (set-up and checks)

The PC has several network ports, so it prints several addresses: try them one by one on the
phone. If no phone can reach the PC, use `http://localhost:8080/sensor` and
`http://localhost:8080/remote` in a normal browser window on the PC itself.

**On the wall PC, open only `/sensor` and `/remote` in other windows.** Never open
`http://localhost:8080` or `/calibrate` a second time: every game page counts as "the wall",
and a calibration accepted while such a window is open can store that window's size, after
which the sensor page shows a false "picture changed size" alarm. (To look at the set-up page
by itself, use `http://localhost:8080/calibrate?stay=1`.) If that happened, close the extra
window and do steps 1 to 3 again with only the wall browser open.

Always start the wall browser with start.bat. By hand, it needs its own profile folder, or Edge
hands the address to an Edge that is already running (even in the background) and the
full-screen and sound options are lost:

    node server.js --lidar
    start "" msedge --kiosk http://localhost:8080 --edge-kiosk-type=fullscreen --autoplay-policy=no-user-gesture-required --no-first-run --user-data-dir="%LOCALAPPDATA%\ChristmasStarChallenge\browser"

To run the game with no sensor at all (mouse and remote only): `node server.js`.

## 3. Mount the sensor

- Bottom centre, on the black strip under the LED, looking up.
- 15 to 20 cm below the bottom edge of the picture.
- The laser plane about **three quarters of the ball's diameter** in front of the LED face:
  **11.5 cm for a 15 cm ball, 9.5 cm for a 12 cm ball**. Closer to the wall is safer than
  further out. Use a bracket you can adjust.
- Ball: soft foam, **12 cm or bigger** (15 cm if hard throws must always count). Small
  tennis-size balls are missed too often.
- Rigid, with a guard: if a ball knocks it, you must redo the set-up.
- Leave the loudspeakers where they are once the set-up is done.

## 4. Set-up on the sensor page (phone)

Open `/sensor`. The top card must say the sensor is **sending**, about **31 sweeps a second**.
If it says offline, go to "If something is wrong" below.

Open **Settings** first and enter the real ball size and the **"Sensor beam distance from the
wall"** (measure it with a ruler).

Then follow the six steps on the page, in order:

1. **Measure the empty wall.** Everybody off the stage for a few seconds.
2. **Mark the targets on the wall.** The wall shows numbered rings one at a time. Press the
   game ball flat on the ring with an open hand from behind and hold still until the ring is
   full, then take it away. Only one ball near the wall. Keep your body and your other hand back.
3. **Check the result and save.** Aim for an average error of a few cm and a wall width close
   to 5.00 m. If one target is marked wrong, redo that target from the phone, then accept.
4. **Check by touch.** Hold the ball anywhere on the wall: a mark must appear under it.
5. **Throw test.** Throw 20 balls, the wall counts the ones it saw. Enter 20 on the phone to
   get the percentage. Try soft and hard throws, centre and corners.
6. **Quiet check.** Nobody at the wall: the count must stay at zero.

Use the ball for every target, never a bare hand: a hand puts the whole calibration about
14 cm off while still showing green.

Then go back to the game from the sensor page and start a game from `/remote`.

## 5. What to send back

On the sensor page, **Record 2 minutes** while you throw balls. The file is saved in
`lidar-data\recordings\` in this folder. Send that file, the throw-test percentage, the ball
size and the plane distance. A recording of real throws is the only way to tune the detector
for your wall.

## If something is wrong

| What you see | What to do |
| --- | --- |
| Sensor page says offline, 0 sweeps | PavoView or Python still open; firewall did not allow Node.js on this network; adapter address is not 192.168.10.67; cable. |
| Server window says "Port 8080 is already in use" | The game is already running in another window, or another program uses port 8080. Close it, start again. |
| Sensor page lists "Sensor input: EADDRINUSE" (the server window says "cannot listen on UDP port 2368") | PavoView or a Python sensor tool holds the sensor port. Close it; the server keeps trying. |
| Phone cannot open the pages | Run the two firewall lines in step 1.7. Check the phone's Wi-Fi address starts like the PC's (for example both `192.168.2.`). If the PC itself opens `http://<its address>:8080/remote` but the phone cannot, the Wi-Fi blocks devices from seeing each other: use a phone hotspot or your own router. Until then open `http://localhost:8080/sensor` and `/remote` on the PC. |
| A target will not fill its ring | Hold the ball still and flat on the ring; check the ball size and plane distance in Settings; make sure nothing else is near the wall. |
| Hits land beside the ball | Redo steps 2 and 3. If the sensor page shows a red "picture changed size" banner, close the wall browser (Alt+F4) and start it again with start.bat; if a second game window on the PC was open during step 3, close it and redo steps 1 to 3. |
| Throws are missed | Note the percentage, ball size and how hard the throws were, and record 2 minutes. Larger, softer balls and the right plane distance help most. |
| No sound on the wall | Start the wall browser with start.bat (it allows sound without a click), check Sound is on in the remote. |

Soft foam balls only: the LEDs on this wall are exposed.
