@echo off
rem Tello Balloon Hunter launcher (double-click, or from PowerShell in the repo folder: .\tello.bat hunt)
rem   tello.bat          real drone: (room map), ROS (driver, localizer, EKF, RViz), a window for the commands
rem   tello.bat hunt     the balloon hunt: (room map), Logitech calibration, balloon detection, ROS, tello_hunt
rem   tello.bat tether   the same, tetherball: the red balloon hangs on a string, the drone hits it again and again
rem   tello.bat lane     tetherball from a lane of 4 points, facing the 49 / 23 corner, hitting it with its back
rem   tello.bat duo      tetherball between 2 points (P1 and the hover point), straight from one to the other
rem   tello.bat lanetour the lane alone, no balloon: flies P1..P4 and back, says how many markers it sees there
rem   tello.bat hang     the hunt on the hanging balloon, no balloon model, attacks it again and again
rem   tello.bat throw    throw the balloon: the drone chases it
rem   tello.bat mock     fake drone, no Wi-Fi, no camera
rem   tello.bat video    the video of the last flight (3D room, drone camera, Logitech), made after the flight
rem RViz is OFF with the real drone (Dec 3: it takes 3 to 4 cores, the drone video got slow): add the word rviz to
rem have it:  tello.bat hunt rviz
rem The drone is switched ON as LATE as possible (Dec 1: twice its video froze after 1-2 min on the pad, warm):
rem everything that does not need it runs first, then "switch the drone ON" -> Wi-Fi -> ROS -> takeoff.
rem Written with goto and no "( ... )" blocks on purpose: a ")" in a message inside a block ends the block early
rem (that is how the balloon detection silently never started on Nov 19).
setlocal EnableDelayedExpansion
cd /d "%~dp0"

rem ---------------------------------------------------------------- settings
set "TELLO_SSID=TELLO-5F897A"
set "TELLO_IF=Wi-Fi 2"
rem the balloon diameter in metres (the red and the blue balloon must have this size)
set "BALLOON_D=0.28"
rem the Logitech camera index (python tools\ext_camera.py list)
set "CAM=0"
rem room map: the frame is fixed by marker 49, its centre 1.95 m above the floor, printed side 0.1889 m
set "MAP_ARGS=--origin 49 --origin-height 1.95 --size 0.1889"
set "WS=~/tello_ws/src/tello-balloon-hunter"
set "ROS_ENV=source /opt/ros/jazzy/setup.bash && source ~/tello_ws/install/setup.bash && source %WS%/scripts/wsl/ros_env.sh"

rem ---------------------------------------------------------------- colours
for /f %%e in ('echo prompt $E^| cmd') do set "E=%%e"
set "OK=%E%[92m  OK  %E%[0m"
set "KO=%E%[91m FAIL %E%[0m"
set "GO=%E%[96m ...  %E%[0m"
set "ASK=%E%[93m  ?   %E%[0m"
set "B=%E%[1m"
set "N=%E%[0m"

set "MODE=%~1"
if "%MODE%"=="" set "MODE=real"
rem tello.bat tether = the hunt in tetherball mode (the red balloon hangs on a string: hit it again and again)
set "HUNT_EXTRA="
if /i "%MODE%"=="tether" set "HUNT_EXTRA= -p tether:=true"
if /i "%MODE%"=="tether" set "MODE=hunt"
rem tello.bat lane = tetherball on a lane: faces the 49 / 23 wall corner, backs into the balloon from P1..P4
rem (balloon hanging at x +0.62, y +1.92 m, centre ~1.82 m: logs\strike_lane_3d.html)
if /i "%MODE%"=="lane" set "HUNT_EXTRA= -p tether:=true -p tether_lane:=true -p face_yaw_deg:=-135.0"
if /i "%MODE%"=="lane" set "MODE=hunt"
rem tello.bat duo = the lane cut to 2 points: P1 (-0.22, +1.92) and the hover point (-0.13, +1.41), one strike from
rem each in turn (balloon hanging at x +0.47, y +2.01 m, centre ~1.69 m: logs\strike_point_3d.html)
if /i "%MODE%"=="duo" set "HUNT_EXTRA= -p tether:=true -p tether_lane:=true -p face_yaw_deg:=-135.0 -p lane:='[-0.22,1.92,-0.13,1.41]'"
if /i "%MODE%"=="duo" set "MODE=hunt"
rem tello.bat lanetour = no balloon: the drone only flies the lane P1..P4 and back, reports the markers it sees
if /i "%MODE%"=="lanetour" set "HUNT_EXTRA= -p lane_tour:=true -p face_yaw_deg:=-135.0"
if /i "%MODE%"=="lanetour" set "MODE=hunt"
rem tello.bat hang = the hunt (no balloon model) on the hanging balloon: stops at its centre, attacks it again
if /i "%MODE%"=="hang" set "HUNT_EXTRA= -p reattack:=true -p through:=0.0"
if /i "%MODE%"=="hang" set "MODE=hunt"
rem tello.bat throw = throw the balloon: the drone chases it
if /i "%MODE%"=="throw" set "HUNT_EXTRA= -p chase:=true"
if /i "%MODE%"=="throw" set "MODE=hunt"
set "LAUNCH_ARGS="
set "STEPS=5"
if /i "%MODE%"=="hunt" set "STEPS=7"
if /i "%MODE%"=="hunt" set "LAUNCH_ARGS=min_wall:=0.4 takeoff_height:=1.8 low_latency_video:=true"
if /i "%MODE%"=="mock" set "LAUNCH_ARGS=mock:=true"
if /i "%MODE%"=="mock" set "STEPS=1"
set /a S=0
set "RVIZ=false"
if /i "%~2"=="rviz" set "RVIZ=true"
if /i "%MODE%"=="mock" set "RVIZ=true"
if /i "%MODE%"=="video" goto video
set "LAUNCH_ARGS=%LAUNCH_ARGS% rviz:=%RVIZ%"

cls
echo.
echo %B%  ==============================================%N%
echo %B%     TELLO BALLOON HUNTER   -   mode: %MODE%%N%
echo %B%  ==============================================%N%
echo.
if /i "%MODE%"=="mock" goto start_ros
echo   Keep the drone %B%OFF%N% for now: it is switched on at the end, just before the takeoff.
echo.

rem ---------------------------------------------------------------- 1. the room map (optional): film the markers
set /a S+=1
echo %ASK% [%S%/%STEPS%] Map the room again?  Do it when markers fell or were moved since the last map.
echo          Y = yes, film the markers with the drone in your hand    N = no, keep config\markers.yaml
choice /c YN /n /t 30 /d N /m "         Your choice [Y/N, N after 30 s]: "
if errorlevel 2 goto map_kept
echo.
echo %B%  Switch the drone ON%N% (LED blinking yellow), keep it in your hand.
call :wifi
if defined WIFI_KO exit /b 1
echo.
echo %B%  How to film the room%N%  (a window shows the drone camera)
echo    - hold the drone in your hand, motors OFF, camera towards the walls
echo    - walk slowly along every wall, 1 to 2 m away, at different heights
echo    - keep 2 or more markers in the image: only those images are saved
echo    - go over the corners again so that each wall is seen with its neighbour
echo    - the red line "STILL TO FILM" lists the markers to film again: go on until it turns green
echo    - then "linked groups: 1" and Esc. A video cut restarts by itself: stop moving, wait
echo.
pause
python tools\room_mapper.py capture
if errorlevel 1 goto map_ko
echo.
echo %B%  Switch the drone OFF now%N% (it cools down while the map is computed; it is switched on again at the end)
echo %GO% computing the map (bundle adjustment, about 5 minutes for 250 images) ...
python tools\room_mapper.py solve %MAP_ARGS%
if errorlevel 1 goto map_ko
echo %OK% room map saved: config\markers.yaml  (the previous one is kept as config\markers.yaml.bak_*)
goto logitech_or_tello
:map_ko
echo %KO% the room map failed (see above); config\markers.yaml is unchanged. Switch the drone OFF.
choice /c CQ /n /m "         C = continue with the previous map,  Q = quit : "
if errorlevel 2 exit /b 1
goto logitech_or_tello
:map_kept
echo %OK% room map kept: config\markers.yaml

:logitech_or_tello
if /i not "%MODE%"=="hunt" goto tello_cal

rem ---------------------------------------------------------------- 2. Logitech: where is it in the room?
set /a S+=1
rem K and distortion are FIXED (checkerboard, config\ext_camera_intrinsics.json): only the camera pose is solved
echo %GO% [%S%/%STEPS%] Logitech camera: placing it in the room from the wall markers  (K fixed: checkerboard; nothing in front of the camera)
:logitech_again
python tools\ext_camera.py locate --cam %CAM%
if not errorlevel 1 goto logitech_ok
echo %KO% the Logitech calibration failed (see above: camera unplugged? wrong index CAM=%CAM%? too few markers?)
choice /c RCQ /n /m "         R = retry,  C = continue with the previous calibration,  Q = quit : "
if errorlevel 3 exit /b 1
if errorlevel 2 goto logitech_kept
goto logitech_again
:logitech_ok
echo %OK% Logitech placed in the room   (check image: logs\ext_camera_locate.jpg, green squares on the markers)
goto tello_cal
:logitech_kept
echo %OK% Logitech: previous calibration kept

rem ---------------------------------------------------------------- 3. the Tello camera calibration, once
:tello_cal
set /a S+=1
if exist config\tello_camera.yaml goto tello_cal_ok
echo %GO% [%S%/%STEPS%] Tello camera: no calibration yet, the checkerboard tool opens  (docs\print\checkerboard_A4.pdf)
echo %B%  Switch the drone ON%N% for the checkerboard views.
call :wifi
if defined WIFI_KO exit /b 1
python tools\calibrate_camera.py
if exist config\tello_camera.yaml goto tello_cal_ok
echo %KO% no Tello camera calibration: the positions would be wrong. Run it again: python tools\calibrate_camera.py
pause
exit /b 1
:tello_cal_ok
echo %OK% [%S%/%STEPS%] Tello camera calibration: config\tello_camera.yaml

rem ---------------------------------------------------------------- 4. the room calibration, Windows -> WSL
set /a S+=1
for /f "delims=" %%p in ('wsl.exe wslpath -a "%~dp0config"') do set "WCFG=%%p"
wsl.exe bash -c "cp '%WCFG%/markers.yaml' '%WCFG%/ext_camera.yaml' %WS%/config/"
if errorlevel 1 goto sync_ko
echo %OK% [%S%/%STEPS%] marker map and Logitech calibration copied to WSL
goto detection
:sync_ko
echo %KO% could not copy config\markers.yaml and config\ext_camera.yaml to WSL (%WS%/config)
pause
exit /b 1

rem ---------------------------------------------------------------- 5. the balloon detection (no drone needed)
:detection
if /i not "%MODE%"=="hunt" goto drone_on
set /a S+=1
start "Balloons - Logitech camera (Esc stops it)" cmd /k python tools\ext_camera.py detect --cam %CAM% --method colour --diameter %BALLOON_D%
echo %OK% [%S%/%STEPS%] balloon detection started  (balloon %BALLOON_D% m)

rem ---------------------------------------------------------------- 6. NOW the drone: on, Wi-Fi
:drone_on
set /a S+=1
echo.
echo %ASK% [%S%/%STEPS%] %B%Everything is ready. Put the drone on the pad (marker 48), camera towards the marker 46 wall,%N%
echo          %B%switch it ON%N%, then press a key. From here to the takeoff: about 30 s.
pause >nul
call :wifi
if defined WIFI_KO exit /b 1

rem ---------------------------------------------------------------- 7. ROS, then the hunt window at once
:start_ros
set /a S+=1
echo %GO% [%S%/%STEPS%] ROS: driver, localizer, EKF, balloons  %LAUNCH_ARGS%
start "Tello ROS - Ctrl+C here lands and stops everything" wsl.exe bash -c "%ROS_ENV% && ros2 launch tello_driver real.launch.py %LAUNCH_ARGS%; echo; read -p 'ROS stopped. Press ENTER to close.'"
echo %OK% ROS window opened  (Ctrl+C in it lands the drone and stops everything)
if /i not "%MODE%"=="hunt" goto commands
start "Tello hunt - ENTER takes off, any key lands" wsl.exe bash -c "%ROS_ENV% && cd %WS% && while true; do ros2 run tello_driver tello_hunt --ros-args -p standby_z:=1.8 -p standby_x:=0.0 -p standby_y:=1.3 -p face_yaw_deg:=-120.0%HUNT_EXTRA%; echo; read -p 'Hunt ended. Put the drone back on the pad, then ENTER = new hunt with the same settings (Ctrl+C = close): '; done; exec bash"
echo.
echo %B%  Ready.%N% The "Tello hunt" window waits for the drone (video + telemetry), then asks for ENTER:
echo  press it %B%straight away%N% (the drone heats up on the ground). Any key in that window lands the drone.
echo  Show the balloon only once the drone holds its position facing the marker 39 wall.
echo  After the flight: Ctrl+C in the ROS window, then   .\tello.bat video   makes the video of the flight.
echo.
goto end

rem ---------------------------------------------------------------- a window for the commands
:commands
timeout /t 8 /nobreak >nul
start "Tello commands" wsl.exe bash -c "%ROS_ENV% && cd %WS% && echo && echo '  ros2 run tello_driver tello_teleop          fly by hand (t take off, g land)' && echo '  ros2 run tello_driver tello_goto 49 35      mission: in front of 49, then 35' && echo '  ros2 run tello_driver tello_hunt            the balloon hunt (better: tello.bat hunt)' && echo '  python3 tools/flight_report.py --band 1.45 2.15   after the flight' && echo && exec bash"
echo %OK% commands window opened
goto end

rem ---------------------------------------------------------------- the video of the last flight
:video
for /f "delims=" %%p in ('wsl.exe wslpath -a "%~dp0."') do set "WREPO=%%p"
echo %GO% making the video of the last flight  (about as long as the flight) ...
wsl.exe bash -c "cd '%WREPO%' && python3 tools/flight_video.py --out logs/videos/last_flight.mp4"
if errorlevel 1 goto video_ko
echo %OK% logs\videos\last_flight.mp4
start "" "%~dp0logs\videos\last_flight.mp4"
goto end
:video_ko
echo %KO% no video (see above)
goto end

rem ---------------------------------------------------------------- subroutine: the USB dongle on the Tello Wi-Fi
:wifi
set "WIFI_KO="
echo %GO% Wi-Fi: "%TELLO_IF%" to %TELLO_SSID%  (drone ON, LED blinking yellow)
set /a tries=0
:wifi_wait
netsh wlan show interfaces | findstr /C:": %TELLO_SSID%" >nul && goto wifi_ok
netsh wlan connect name="%TELLO_SSID%" interface="%TELLO_IF%" >nul 2>&1
timeout /t 3 /nobreak >nul
set /a tries+=1
if !tries! lss 20 goto wifi_wait
echo %KO% no connection to %TELLO_SSID% after 60 s
echo          - is the drone on, LED blinking yellow?  switch it off and on again
echo          - is the dongle plugged in?  its name must be "%TELLO_IF%": netsh wlan show interfaces
pause
set "WIFI_KO=1"
exit /b 1
:wifi_ok
echo %OK% connected to %TELLO_SSID%
rem Dec 8: after the drone was switched off and on, Windows still showed the dongle "connected" with its old address,
rem but the drone did not answer at all (the driver: "No answer from the Tello", 3 times that afternoon). So the
rem drone must answer a ping (ICMP: not a client, the driver stays its first one); if not, a fresh connection.
set "WIFI_RESET="
set /a ptries=0
set /a plim=3
:wifi_ping
ping -n 1 -w 1000 192.168.10.1 | findstr /C:"TTL=" >nul && goto wifi_answers
set /a ptries+=1
if !ptries! lss !plim! goto wifi_ping
if defined WIFI_RESET goto wifi_dead
set "WIFI_RESET=1"
echo %GO% the drone does not answer on its Wi-Fi (an old connection, from before it was switched off): reconnecting
netsh wlan disconnect interface="%TELLO_IF%" >nul 2>&1
ping -n 4 127.0.0.1 >nul
netsh wlan connect name="%TELLO_SSID%" interface="%TELLO_IF%" >nul 2>&1
set /a ptries=0
set /a plim=20
goto wifi_ping
:wifi_dead
echo %KO% connected to %TELLO_SSID%, but the drone does not answer
echo          switch the drone off and on, wait for the LED blinking yellow, then press a key (it tries again)
pause >nul
goto wifi
:wifi_answers
echo %OK% the drone answers on its Wi-Fi
if defined WIFI_KEEP exit /b 0
set "WIFI_KEEP=1"
start "Tello Wi-Fi - reconnects the drone" /min cmd /c tools\wifi_keep.bat "%TELLO_SSID%" "%TELLO_IF%"
exit /b 0

:end
endlocal
