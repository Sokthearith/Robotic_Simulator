@echo off

rem DC_LAB Robotic Studio v7.4 - Robot Builder (no hardware needed) - double-click to start. Close this window (or Ctrl+C) to stop.

cd /d "%~dp0"

python -c "import aiohttp, serial" 2>nul || (

    echo Installing the studio's Python packages ^(first run only^)...

    python -m pip install -r requirements.txt

)

python dc_lab_studio.py --page builder

pause

