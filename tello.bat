@echo off
rem Tello Balloon Hunter launcher (double-click, or from PowerShell in the repo folder: .\tello.bat hunt)
rem   tello.bat          real drone: Wi-Fi, (room map), ROS (driver, localizer, EKF, RViz), a window for the commands
rem   tello.bat hunt     the balloon hunt: Wi-Fi, (room map), Logitech calibration, ROS, balloon detection, tello_hunt
rem   tello.bat mock     fake drone, no Wi-Fi, no camera
rem Written with goto and no "( ... )" blocks on purpose: a ")" in a message inside a block ends the block early
rem (that is how the balloon detection silently never started on Nov 19).
setlocal EnableDelayedExpansion
cd /d "%~dp0"

rem ---------------------------------------------------------------- settings
set "TELLO_SSID=TELLO-5F897A"
set "TELLO_IF=Wi-Fi 2"
rem the balloon: always the same size, the short side of a US Letter sheet (8.5 in = 21.6 cm)
set "BALLOON_D=0.216"
rem the Logitech camera index (python tools\ext_camera.py list)
set "CAM=1"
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
set "LAUNCH_ARGS="
set "STEPS=5"
if /i "%MODE%"=="hunt" set "STEPS=7"
if /i "%MODE%"=="hunt" set "LAUNCH_ARGS=min_wall:=0.4 takeoff_height:=1.5"
if /i "%MODE%"=="mock" set "LAUNCH_ARGS=mock:=true"
if /i "%MODE%"=="mock" set "STEPS=1"
set /a S=0

cls
echo.
echo %B%  ==============================================%N%
echo %B%     TELLO BALLOON HUNTER   -   mode: %MODE%%N%
echo %B%  ==============================================%N%
echo.
if /i "%MODE%"=="mock" goto start_ros

rem ---------------------------------------------------------------- 1. Wi-Fi: the USB dongle on the Tello
set /a S+=1
:wifi_again
echo %GO% [%S%/%STEPS%] Wi-Fi: "%TELLO_IF%" to %TELLO_SSID%  (drone ON, LED blinking yellow)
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
exit /b 1
:wifi_ok
echo %OK% connected to %TELLO_SSID%
if defined MAPPED goto logitech_or_tello

rem ---------------------------------------------------------------- 2. the room map (optional): film the markers
set /a S+=1
echo.
echo %ASK% [%S%/%STEPS%] Map the room again?  Do it when markers fell or were moved since the last map.
echo          Y = yes, film the markers with the drone in your hand    N = no, keep config\markers.yaml
choice /c YN /n /t 30 /d N /m "         Your choice [Y/N, N after 30 s]: "
if errorlevel 2 goto map_kept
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
echo %GO% computing the map (bundle adjustment, about 5 minutes for 250 images) ...
python tools\room_mapper.py solve %MAP_ARGS%
if errorlevel 1 goto map_ko
echo %OK% room map saved: config\markers.yaml  (the previous one is kept as config\markers.yaml.bak_*)
echo.
echo %B%  Switch the drone OFF and ON again%N% (it answers only its first program), put it on the pad, then
pause
set "MAPPED=1"
goto wifi_again
:map_ko
echo %KO% the room map failed (see above); config\markers.yaml is unchanged
choice /c CQ /n /m "         C = continue with the previous map,  Q = quit : "
if errorlevel 2 exit /b 1
goto logitech_or_tello
:map_kept
echo %OK% room map kept: config\markers.yaml

:logitech_or_tello
if /i not "%MODE%"=="hunt" goto tello_cal

rem ---------------------------------------------------------------- 3. Logitech: where is it in the room?
set /a S+=1
echo %GO% [%S%/%STEPS%] Logitech camera: calibration on the wall markers  (nothing in front of the camera)
:logitech_again
python tools\ext_camera.py locate --cam %CAM%
if not errorlevel 1 goto logitech_ok
echo %KO% the Logitech calibration failed (see above: camera unplugged? wrong index CAM=%CAM%? too few markers?)
choice /c RCQ /n /m "         R = retry,  C = continue with the previous calibration,  Q = quit : "
if errorlevel 3 exit /b 1
if errorlevel 2 goto logitech_kept
goto logitech_again
:logitech_ok
echo %OK% Logitech calibrated   (check image: logs\ext_camera_locate.jpg, green squares on the markers)
goto tello_cal
:logitech_kept
echo %OK% Logitech: previous calibration kept

rem ---------------------------------------------------------------- 4. the Tello camera calibration, once
:tello_cal
set /a S+=1
if exist config\tello_camera.yaml goto tello_cal_ok
echo %GO% [%S%/%STEPS%] Tello camera: no calibration yet, the checkerboard tool opens  (docs\print\checkerboard_A4.pdf)
python tools\calibrate_camera.py
if exist config\tello_camera.yaml goto tello_cal_ok
echo %KO% no Tello camera calibration: the positions would be wrong. Run it again: python tools\calibrate_camera.py
pause
exit /b 1
:tello_cal_ok
echo %OK% [%S%/%STEPS%] Tello camera calibration: config\tello_camera.yaml

rem ---------------------------------------------------------------- 5. the room calibration, Windows -> WSL
set /a S+=1
for /f "delims=" %%p in ('wsl.exe wslpath -a "%~dp0config"') do set "WCFG=%%p"
wsl.exe bash -c "cp '%WCFG%/markers.yaml' '%WCFG%/ext_camera.yaml' %WS%/config/"
if errorlevel 1 goto sync_ko
echo %OK% [%S%/%STEPS%] marker map and Logitech calibration copied to WSL
goto start_ros
:sync_ko
echo %KO% could not copy config\markers.yaml and config\ext_camera.yaml to WSL (%WS%/config)
pause
exit /b 1

rem ---------------------------------------------------------------- 6. ROS
:start_ros
set /a S+=1
echo %GO% [%S%/%STEPS%] ROS: driver, localizer, EKF, balloons, RViz  %LAUNCH_ARGS%
start "Tello ROS - Ctrl+C here lands and stops everything" wsl.exe bash -c "%ROS_ENV% && ros2 launch tello_driver real.launch.py %LAUNCH_ARGS%; echo; read -p 'ROS stopped. Press ENTER to close.'"
echo %OK% ROS window opened  (Ctrl+C in it lands the drone and stops everything)
if /i not "%MODE%"=="hunt" goto commands

rem ---------------------------------------------------------------- 7. the balloon detection and the hunt
set /a S+=1
start "Balloons - Logitech camera (Esc stops it)" cmd /k python tools\ext_camera.py detect --cam %CAM% --method colour --diameter %BALLOON_D%
echo %OK% [%S%/%STEPS%] balloon detection started  (balloon %BALLOON_D% m)
echo %GO% waiting 15 s for the driver to reach the drone, then the hunt window opens ...
timeout /t 15 /nobreak >nul
start "Tello hunt - ENTER takes off, any key lands" wsl.exe bash -c "%ROS_ENV% && cd %WS% && ros2 run tello_driver tello_hunt; echo; exec bash"
echo.
echo %B%  Ready.%N% In RViz, check that the red sphere sits on the real balloon, then press ENTER in the
echo  "Tello hunt" window to take off. Any key in that window lands the drone.
echo.
goto end

rem ---------------------------------------------------------------- a window for the commands
:commands
timeout /t 8 /nobreak >nul
start "Tello commands" wsl.exe bash -c "%ROS_ENV% && cd %WS% && echo && echo '  ros2 run tello_driver tello_teleop          fly by hand (t take off, g land)' && echo '  ros2 run tello_driver tello_goto 49 35      mission: in front of 49, then 35' && echo '  ros2 run tello_driver tello_hunt            the balloon hunt (better: tello.bat hunt)' && echo '  python3 tools/flight_report.py --band 1.7 2.15   after the flight' && echo && exec bash"
echo %OK% commands window opened
:end
endlocal
