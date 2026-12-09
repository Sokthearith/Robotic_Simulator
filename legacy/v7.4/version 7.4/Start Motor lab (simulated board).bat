@echo off

rem DC_LAB Robotic Studio v7.4 Motor lab with a SIMULATED DCLabRobot board (no hardware needed).

cd /d "%~dp0"

python -c "import aiohttp, serial" 2>nul || (

    echo Installing the studio's Python packages ^(first run only^)...

    python -m pip install -r requirements.txt

)

python tools\simulated_board.py --lab

pause

