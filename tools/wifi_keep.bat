@echo off
rem Keeps the USB dongle on the drone's Wi-Fi: reconnects at once when it drops (Dec 3: Windows cut it 65 s after the
rem connection, 7 times in 4 days, and came back only 70 s later). Started by tello.bat, stops by itself after 2 min
rem without the drone.      wifi_keep.bat <SSID> <interface>
setlocal EnableDelayedExpansion
set "SSID=%~1"
set "IF=%~2"
set /a lost=0
echo Keeping "%IF%" on %SSID%. Leave this window open during the flight.
:loop
netsh wlan show interfaces | findstr /C:": %SSID%" >nul && goto on
set /a lost+=1
if !lost! equ 1 echo %time%  Wi-Fi LOST, reconnecting
netsh wlan connect name="%SSID%" interface="%IF%" >nul 2>&1
if !lost! geq 60 goto gone
ping -n 3 127.0.0.1 >nul
goto loop
:on
if !lost! gtr 0 echo %time%  Wi-Fi back
set /a lost=0
ping -n 2 127.0.0.1 >nul
goto loop
:gone
echo %time%  no %SSID% for 2 min: stopped (drone off?)
ping -n 6 127.0.0.1 >nul
exit /b 0
