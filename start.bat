@echo off
rem Christmas Star Challenge: one double-click start for the Windows wall PC.
rem   start.bat                  server with the ball sensor, then Chrome (or Edge) full screen on the wall
rem   start.bat nosensor         the same without the ball sensor
rem   start.bat --replay f.pavo  any other server options are passed on as they are, and they
rem                              replace the default --lidar: to keep the sensor, include it,
rem                              e.g. start.bat --lidar --lidar-port 2369
rem Close the black server window to stop the game.
setlocal
cd /d "%~dp0"
if "%PORT%"=="" set PORT=8080

if /i "%~1"=="__server" goto server

where node >nul 2>nul
if errorlevel 1 (
  echo Node.js was not found. Install the LTS version from https://nodejs.org and start again.
  pause
  exit /b 1
)

set "ARGS=%*"
if "%~1"=="" set "ARGS=--lidar"
if /i "%~1"=="nosensor" set "ARGS="

rem The server runs in its own window and is started again if it ever stops.
start "Christmas Star Challenge server" /min cmd /c ""%~f0" __server %ARGS%"

rem Wait until the server answers (at most about 30 seconds).
set TRIES=0
:wait
set /a TRIES+=1
curl -s -o nul http://localhost:%PORT%/ 2>nul && goto browser
if %TRIES% geq 30 goto browser
timeout /t 1 /nobreak >nul
goto wait

:browser
rem A profile folder of its own: Chrome then always starts as a new program, so the kiosk and
rem sound options take effect even when another Chrome window is already open.
set "PROFILE=%LOCALAPPDATA%\ChristmasStarChallenge\browser"
set "CHROME="
if exist "%ProgramFiles%\Google\Chrome\Application\chrome.exe" set "CHROME=%ProgramFiles%\Google\Chrome\Application\chrome.exe"
if exist "%ProgramFiles(x86)%\Google\Chrome\Application\chrome.exe" set "CHROME=%ProgramFiles(x86)%\Google\Chrome\Application\chrome.exe"
if exist "%LOCALAPPDATA%\Google\Chrome\Application\chrome.exe" set "CHROME=%LOCALAPPDATA%\Google\Chrome\Application\chrome.exe"
rem No Chrome: use Microsoft Edge, which every Windows PC has.
if "%CHROME%"=="" goto edge
start "" "%CHROME%" --kiosk --autoplay-policy=no-user-gesture-required --no-first-run --no-default-browser-check --disable-session-crashed-bubble --user-data-dir="%PROFILE%" http://localhost:%PORT%
exit /b 0

:edge
set "EDGE=msedge"
if exist "%ProgramFiles(x86)%\Microsoft\Edge\Application\msedge.exe" set "EDGE=%ProgramFiles(x86)%\Microsoft\Edge\Application\msedge.exe"
if exist "%ProgramFiles%\Microsoft\Edge\Application\msedge.exe" set "EDGE=%ProgramFiles%\Microsoft\Edge\Application\msedge.exe"
rem Alt+F4 closes the full-screen window.
start "" "%EDGE%" --kiosk http://localhost:%PORT% --edge-kiosk-type=fullscreen --autoplay-policy=no-user-gesture-required --no-first-run --user-data-dir="%PROFILE%"
exit /b 0

:server
shift
set "ARGS="
:collect
if "%~1"=="" goto run
set "ARGS=%ARGS% %1"
shift
goto collect
:run
title Christmas Star Challenge server - keep this window open
node server.js%ARGS%
rem Code 3: the port is taken (the game already runs in another window). Starting again would
rem only fail again, so stop here and leave the message readable.
if "%ERRORLEVEL%"=="3" goto portbusy
echo.
echo The server stopped. Starting it again in 3 seconds. Close this window to stop for good.
timeout /t 3 /nobreak >nul
goto run

:portbusy
echo This window is not needed. Press a key to close it.
pause >nul
exit /b 3
