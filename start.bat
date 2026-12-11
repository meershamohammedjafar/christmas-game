@echo off
rem Christmas Star Challenge: one double-click start for the Windows wall PC.
rem   start.bat                  server with the ball sensor, then Chrome (or Edge) full screen on the wall
rem   start.bat nosensor         the same without the ball sensor
rem   start.bat --replay f.pavo  any other server options are passed on as they are, and they
rem                              replace the default --lidar: to keep the sensor, include it,
rem                              e.g. start.bat --lidar --lidar-port 2369
rem Close the black server window to stop the game.
rem Starting it again while the game runs starts no second server: it opens the wall browser
rem again if that was closed, and does nothing while the game is still showing.
rem Not run on Windows by its author: read the messages in the two windows on the first start.
setlocal
cd /d "%~dp0"
if "%PORT%"=="" set PORT=8080

if /i "%~1"=="__server" goto server

if not exist "server.js" goto nofolder
where node >nul 2>nul
if errorlevel 1 goto nonode

set "ARGS=%*"
if "%~1"=="" set "ARGS=--lidar"
if /i "%~1"=="nosensor" set "ARGS="

rem Already running? That is a second double-click, or the wall browser was closed with Alt+F4.
rem Then no second server: it could only fail on the taken port and leave a dead window.
rem The running server is asked whether a game page is showing; it answers WALL_OPEN=0 or
rem WALL_OPEN=1 (another program on the port, or a server of an older build, answers neither).
rem None showing: only the wall browser is opened. One showing: nothing is started, because a
rem second game page would play and count on its own (two games, the sound twice).
curl -s -m 2 http://127.0.0.1:%PORT%/api/wall-open 2>nul | findstr /c:"WALL_OPEN=0" >nul 2>nul && goto reopen
curl -s -m 2 http://127.0.0.1:%PORT%/api/wall-open 2>nul | findstr /c:"WALL_OPEN=" >nul 2>nul && goto showing

rem The server runs in its own window and is started again if it ever stops.
rem The file is called by its name only: this folder is the current one, so nothing in the
rem folder path can break the line.
start "Christmas Star Challenge server" /min cmd /c ""%~nx0" __server %ARGS%"

rem Wait until the server answers (at most about 30 seconds).
set TRIES=0
:wait
set /a TRIES+=1
curl -s -m 2 -o nul http://127.0.0.1:%PORT%/ 2>nul && goto browser
if %TRIES% geq 30 goto noanswer
timeout /t 1 /nobreak >nul
goto wait

:reopen
echo The game server is already running. Opening the wall browser only.
goto browser

:showing
echo The game is already running and showing on this PC, so nothing was started.
echo To start the wall browser again, close it first (Alt+F4 on the wall), then start this again.
echo To stop everything, close the window "Christmas Star Challenge server".
timeout /t 10 >nul
exit /b 0

:noanswer
echo The server did not answer on port %PORT%. Look at the window "Christmas Star Challenge server" for the reason.
echo The wall browser is opened anyway.

:browser
rem A profile folder of its own: the browser then always starts as a new program, so the kiosk and
rem sound options take effect even when another browser window is already open. One folder per
rem browser: Chrome and Edge do not read each other's profile.
set "CHROME="
if exist "%ProgramFiles%\Google\Chrome\Application\chrome.exe" set "CHROME=%ProgramFiles%\Google\Chrome\Application\chrome.exe"
if exist "%ProgramFiles(x86)%\Google\Chrome\Application\chrome.exe" set "CHROME=%ProgramFiles(x86)%\Google\Chrome\Application\chrome.exe"
if exist "%LOCALAPPDATA%\Google\Chrome\Application\chrome.exe" set "CHROME=%LOCALAPPDATA%\Google\Chrome\Application\chrome.exe"
rem No Chrome: use Microsoft Edge, which every Windows PC has.
if "%CHROME%"=="" goto edge
set "PROFILE=%LOCALAPPDATA%\ChristmasStarChallenge\browser-chrome"
start "" "%CHROME%" --kiosk --autoplay-policy=no-user-gesture-required --no-first-run --no-default-browser-check --disable-session-crashed-bubble --user-data-dir="%PROFILE%" http://localhost:%PORT%
exit /b 0

:edge
set "PROFILE=%LOCALAPPDATA%\ChristmasStarChallenge\browser"
set "EDGE=msedge"
if exist "%ProgramFiles(x86)%\Microsoft\Edge\Application\msedge.exe" set "EDGE=%ProgramFiles(x86)%\Microsoft\Edge\Application\msedge.exe"
if exist "%ProgramFiles%\Microsoft\Edge\Application\msedge.exe" set "EDGE=%ProgramFiles%\Microsoft\Edge\Application\msedge.exe"
rem Alt+F4 closes the full-screen window. Edge keeps nothing of this window when it closes.
start "" "%EDGE%" --kiosk http://localhost:%PORT% --edge-kiosk-type=fullscreen --autoplay-policy=no-user-gesture-required --no-first-run --user-data-dir="%PROFILE%"
exit /b 0

:nofolder
echo server.js is not next to this file. Unzip the whole folder first, then start start.bat from the unzipped folder.
pause
exit /b 1

:nonode
echo Node.js was not found. Install the LTS version from https://nodejs.org and start again.
pause
exit /b 1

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
rem only fail again, so stop here and leave the message readable for a while.
if "%ERRORLEVEL%"=="3" goto portbusy
echo.
echo The server stopped. Starting it again in 3 seconds. Close this window to stop for good.
timeout /t 3 /nobreak >nul
goto run

:portbusy
echo This window is not needed. It closes by itself in 30 seconds.
timeout /t 30 >nul
exit /b 3
