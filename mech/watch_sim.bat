@echo off
cd /d "%~dp0"
set "PATH=%USERPROFILE%\.local\bin;%PATH%"
echo 1 stand   2 crouch and stand up   3 shift weight   4 lift one foot   5 smooth walk   6 arms only   7 old slow walk
echo Arrow keys: push    Enter: reset    Mouse drag: turn the view
cad run sim\live.py
pause
