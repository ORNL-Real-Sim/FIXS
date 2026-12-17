@echo off
REM Starts SUMO (GUI) and TrafficLayer for fixs_echo.slx. Then open fixs_echo.slx and press Run.
REM   run_fixs_echo.bat           three egos           (config_multi.yaml, the model's own setting)
REM   run_fixs_echo.bat one       one ego              (config.yaml)
REM   run_fixs_echo.bat traffic   ego + traffic, 150 m (config_traffic.yaml; set Max traffic vehicles, e.g. 40)
REM TrafficLayer: %FIXS_TRAFFICLAYER% if set, else this checkout's build.
REM Its SUMO runtime: %FIXS_LIBSUMO_BIN% if set, else this checkout's CommonLib\libsumo\bin.
setlocal
set "HERE=%~dp0"
set "REPO=%HERE%..\..\.."
set "ECHO=%REPO%\tests\Python\SimpleEchoClient"
set "CFG=config_multi.yaml"
set "SUMOCFG=%HERE%multi_ego.sumocfg"
if /I "%~1"=="one" (
    set "CFG=config.yaml"
    set "SUMOCFG=%ECHO%\simple_loop.sumocfg"
)
if /I "%~1"=="traffic" (
    set "CFG=config_traffic.yaml"
    set "SUMOCFG=%ECHO%\simple_loop_traffic.sumocfg"
)
set "TL=%FIXS_TRAFFICLAYER%"
if not defined TL set "TL=%REPO%\TrafficLayer\x64\Release\TrafficLayer.exe"
if not exist "%TL%" set "TL=%REPO%\build\TrafficLayer.exe"
if not exist "%TL%" (
    echo TrafficLayer.exe not found. Build it, or set FIXS_TRAFFICLAYER to one.
    exit /b 1
)
set "LIBSUMO=%FIXS_LIBSUMO_BIN%"
if not defined LIBSUMO set "LIBSUMO=%REPO%\CommonLib\libsumo\bin"
set "PATH=%LIBSUMO%;%PATH%"

start "SUMO" sumo-gui -c "%SUMOCFG%" --remote-port 1337 --step-length 0.1 --num-clients 1 --start --delay 50
timeout /t 2 /nobreak >nul
start "TrafficLayer" /D "%HERE%" "%TL%" -f "%CFG%"

echo.
echo SUMO and TrafficLayer are starting with %CFG%.
if /I "%CFG%"=="config_multi.yaml" (
    echo In MATLAB: open %HERE%fixs_echo.slx and press Run.
) else (
    echo In MATLAB: open %HERE%fixs_echo.slx, set the FIXS block's Config file to %CFG%, and press Run.
)
echo If MATLAB does not find the FIXS block: python "%REPO%\scripts\cosim\run_cosim.py" --setup matlab, then restart MATLAB.
endlocal
