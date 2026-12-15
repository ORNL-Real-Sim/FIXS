@echo off
REM Starts SUMO (GUI) and TrafficLayer for fixs_echo.slx. Then open fixs_echo.slx and press Run.
REM   run_fixs_echo.bat           one ego              (config.yaml)
REM   run_fixs_echo.bat traffic   ego + traffic, 150 m (config_traffic.yaml; set Max vehicles, e.g. 40)
REM TrafficLayer: %FIXS_TRAFFICLAYER% if set, else this checkout's build.
setlocal
set "HERE=%~dp0"
set "REPO=%HERE%..\..\.."
set "ECHO=%REPO%\tests\Python\SimpleEchoClient"
set "CFG=config.yaml"
set "SUMOCFG=simple_loop.sumocfg"
if /I "%~1"=="traffic" (
    set "CFG=config_traffic.yaml"
    set "SUMOCFG=simple_loop_traffic.sumocfg"
)
set "TL=%FIXS_TRAFFICLAYER%"
if not defined TL set "TL=%REPO%\TrafficLayer\x64\Release\TrafficLayer.exe"
if not exist "%TL%" set "TL=%REPO%\build\TrafficLayer.exe"
if not exist "%TL%" (
    echo TrafficLayer.exe not found. Build it, or set FIXS_TRAFFICLAYER to one.
    exit /b 1
)

start "SUMO" sumo-gui -c "%ECHO%\%SUMOCFG%" --remote-port 1337 --step-length 0.1 --num-clients 1 --start --delay 50
timeout /t 2 /nobreak >nul
start "TrafficLayer" /D "%HERE%" "%TL%" -f "%CFG%"

echo.
echo SUMO and TrafficLayer are starting with %CFG%.
echo In MATLAB: open %HERE%fixs_echo.slx, set the FIXS block's Config file to %CFG%, and press Run.
endlocal
