@echo off
setlocal enabledelayedexpansion

echo ==============================
echo RealSim FIXS Release Builder
echo ==============================
echo.

REM Set paths
set "SCRIPT_DIR=%~dp0"
for %%I in ("%SCRIPT_DIR%..\..") do set "SOURCE_PATH=%%~fI"
set "RELEASE_PATH=%SOURCE_PATH%\build"
set "DEPS_FILE=%SOURCE_PATH%\dependencies.yaml"
set "YAML_HELPER=%SCRIPT_DIR%yaml_helper.ps1"

REM Set build configuration for dispatch (component scripts will use this)
set "RS_BUILD_CONFIG=Release"

REM Automation mode: when RS_FIXS_AUTOMATION is set (e.g. the release CI on a
REM hosted runner), skip the steps that need a licensed toolchain - VISSIM
REM DriverModel (3), CarMaker (5a), dSPACE (5b), MATLAB MEX (6). On this 0.9.0
REM train VirtualEnvironment (step 4) is SDK-free (#174), so it STILL builds on
REM the hosted runner and VirtualEnvironment.lib ships in the alpha_v0.9.0 zip.
REM The remaining proprietary binaries return via the ProprietaryBinaries bundle
REM (see #191).
if defined RS_FIXS_AUTOMATION (
    echo [automation] RS_FIXS_AUTOMATION set - skipping proprietary steps 3/5a/5b/6; step 4 builds.
    echo.
)

REM Set up shared log files
set "RS_BUILD_LOG=%SCRIPT_DIR%build.log"
set "RS_BUILD_SUMMARY=%SCRIPT_DIR%build_summary.log"

REM Initialize log files
>"%RS_BUILD_LOG%" echo RealSim FIXS Build Log
>>"%RS_BUILD_LOG%" echo =====================
>>"%RS_BUILD_LOG%" echo Build started: %date% %time%
>>"%RS_BUILD_LOG%" echo.
>"%RS_BUILD_SUMMARY%" echo RealSim FIXS Build Summary
>>"%RS_BUILD_SUMMARY%" echo ==========================
>>"%RS_BUILD_SUMMARY%" echo Build started: %date% %time%
>>"%RS_BUILD_SUMMARY%" echo.

REM Parse versions from dependencies.yaml
set "MATLAB_VERSION="
set "CARMAKER_VERSIONS="
set "YAML_MATLAB_VERSION="
set "YAML_MATLAB_DIR="
if exist "%YAML_HELPER%" (
    for /f "usebackq tokens=* delims=" %%I in (`powershell -NoProfile -ExecutionPolicy Bypass -File "%YAML_HELPER%" -File "%DEPS_FILE%" -Section "matlab"`) do set "MATLAB_VERSION=%%~I"
    for /f "usebackq tokens=* delims=" %%I in (`powershell -NoProfile -ExecutionPolicy Bypass -File "%YAML_HELPER%" -File "%DEPS_FILE%" -Section "carmaker" -ListKey "versions" -ReturnList`) do set "CARMAKER_VERSIONS=%%~I"
    for /f "usebackq tokens=* delims=" %%I in (`powershell -NoProfile -ExecutionPolicy Bypass -File "%YAML_HELPER%" -File "%DEPS_FILE%" -Section "yaml_matlab"`) do set "YAML_MATLAB_VERSION=%%~I"
    for /f "usebackq tokens=* delims=" %%I in (`powershell -NoProfile -ExecutionPolicy Bypass -File "%YAML_HELPER%" -File "%DEPS_FILE%" -Section "yaml_matlab" -Key "location"`) do set "YAML_MATLAB_DIR=%%~I"
)
if not defined MATLAB_VERSION (
    echo ERROR: MATLAB version not found in dependencies.yaml
    exit /b 1
)

echo Using versions from dependencies.yaml:
echo   MATLAB: %MATLAB_VERSION%
if defined CARMAKER_VERSIONS (
    echo   CarMaker: %CARMAKER_VERSIONS%
) else (
    echo   CarMaker: [not configured - CarMaker steps may be skipped]
)
echo.

REM Clean and create build directory
echo Cleaning build directory...
if exist "%RELEASE_PATH%" (
    rmdir /S /Q "%RELEASE_PATH%"
)
mkdir "%RELEASE_PATH%"

REM Capture build start time
set "BUILD_START=%date% %time%"
set "BUILD_START_SECONDS=%time:~0,2%%time:~3,2%%time:~6,2%"

REM ====================================
REM Step 0: Generate Version Header
REM ====================================
echo [0/9] Generating version header (RealSimVersion.h)...
call powershell -NoProfile -ExecutionPolicy Bypass -File "%SCRIPT_DIR%..\generate_version.ps1"
if %ERRORLEVEL% neq 0 (
    echo WARNING: Version header generation failed. Using existing or default version.
)
echo.

REM ============================================================
REM Step 1: Initialize the clone (submodules, native deps, yaml-cpp)
REM   Idempotent - each sub-step short-circuits when already done.
REM   This is what makes `dispatch.bat` work on a FRESH CLONE: since
REM   #238 CommonLib\libsumo is no longer committed to git, and
REM   TrafficLayer links libsumocpp.lib directly, so step 2 cannot
REM   build until it has been fetched. Required deps failing here is
REM   fatal; optional ones (ProprietaryFiles, libcarla) only warn.
REM ============================================================
echo [1/9] Initializing clone (submodules, native deps, yaml-cpp)...
call powershell -NoProfile -ExecutionPolicy Bypass -File "%SCRIPT_DIR%..\initialize_fixs.ps1" -RepoRoot "%SOURCE_PATH%"
if %ERRORLEVEL% neq 0 (
    echo ERROR: Clone initialization failed - a required dependency is missing!
    goto :failed
)
echo.

REM ====================================
REM Step 2: Compile Core Components
REM ====================================
echo [2/9] Compiling core components (TrafficLayer)...
call "%~dp0\2_core_components.bat" inline
if %ERRORLEVEL% neq 0 (
    echo ERROR: Failed to compile core components!
    goto :failed
)
echo.

REM ====================================
REM Step 3: Compile VISSIM Components
REM ====================================
echo [3/9] Compiling VISSIM components...
if defined RS_FIXS_AUTOMATION (
    echo   Skipped: proprietary step - built on a licensed workstation.
) else (
    call "%~dp0\3_vissim_components.bat" inline
    if !ERRORLEVEL! neq 0 (
        echo WARNING: VISSIM components build failed or skipped
    )
)
echo.

REM ====================================
REM Step 4: Compile VirtualEnvironment
REM ====================================
echo [4/9] Compiling VirtualEnvironment...
call "%~dp0\4_virtual_environment.bat" inline
if %ERRORLEVEL% neq 0 (
    echo WARNING: VirtualEnvironment build failed or skipped
)
echo.

REM ============================================================
REM Step 4c: Carla virtual environment (libcarla + VirCarlaEnv)
REM   PUBLIC component (open-source Carla) - NOT gated by
REM   RS_FIXS_AUTOMATION; it builds on CI too. Skips internally
REM   when Carla is not configured (~/.fixs/carla.json). #109.
REM   A skip exits 0; a nonzero exit is a real build failure, which
REM   is fatal under RS_FIXS_AUTOMATION: the release ships Carla, so
REM   it must not ship without VirCarlaEnv.exe. #380.
REM ============================================================
echo [4c/9] Building Carla virtual environment (VirCarlaEnv)...
call powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0\4c_carla_virenv.ps1" -RunMode inline
if !ERRORLEVEL! neq 0 (
    if defined RS_FIXS_AUTOMATION (
        echo ERROR: VirCarlaEnv build failed - a release must not ship without it
        goto :failed
    )
    echo WARNING: VirCarlaEnv build failed
)
echo.

REM ====================================
REM Step 5a: Compile CarMaker Components
REM ====================================
echo [5a/9] Compiling CarMaker components...
if defined RS_FIXS_AUTOMATION (
    echo   Skipped: proprietary step - built on a licensed workstation.
) else (
    call powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0\5a_carmaker_components.ps1" -RunMode inline
    if !ERRORLEVEL! neq 0 (
        echo WARNING: CarMaker components build failed or skipped
    )
)
echo.

REM ====================================
REM Step 5b: Compile dSPACE Libraries for CarMaker
REM ====================================
echo [5b/9] Compiling dSPACE libraries for CarMaker...
if defined RS_FIXS_AUTOMATION (
    echo   Skipped: proprietary step - built on a licensed workstation.
) else (
    call powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0\5b_carmaker_dspace.ps1" -RunMode inline
    if !ERRORLEVEL! neq 0 (
        echo WARNING: dSPACE library build failed or skipped
    )
)
echo.

REM ====================================
REM Step 6: Build RealSimSocket MEX
REM ====================================
echo [6/9] Building RealSimSocket MEX...
if defined RS_FIXS_AUTOMATION (
    echo   Skipped: proprietary step - built on a licensed workstation.
) else (
    call powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0\6_mex_realsim_socket.ps1" -RunMode inline
    if !ERRORLEVEL! neq 0 (
        echo WARNING: RealSimSocket MEX build failed or skipped
    )
)
echo.

REM ====================================
REM Step 7: Copy Files to Build Directory
REM ====================================

echo [7/9] Copying files to build directory...

REM Release executables
echo Copying executables...
if exist "%SOURCE_PATH%\TrafficLayer\x64\Release\TrafficLayer.exe" (
    copy /Y "%SOURCE_PATH%\TrafficLayer\x64\Release\TrafficLayer.exe" "%RELEASE_PATH%\TrafficLayer.exe" >nul
) else (
    echo WARNING: TrafficLayer.exe not found
)

REM Release VirtualEnvironment library
echo Copying VirtualEnvironment library...
if exist "%SOURCE_PATH%\VirtualEnvironment\x64\Release\VirtualEnvironment.lib" (
    copy /Y "%SOURCE_PATH%\VirtualEnvironment\x64\Release\VirtualEnvironment.lib" "%RELEASE_PATH%\VirtualEnvironment.lib" >nul
) else (
    echo WARNING: VirtualEnvironment.lib not found
)

REM Release CommonLib - libraries only
echo Copying CommonLib libraries...
if exist "%SOURCE_PATH%\CommonLib\libsumo" (
    xcopy /Y /E /I "%SOURCE_PATH%\CommonLib\libsumo" "%RELEASE_PATH%\CommonLib\libsumo" >nul
)
if defined YAML_MATLAB_DIR (
    if exist "%SOURCE_PATH%\%YAML_MATLAB_DIR%" (
        for %%d in ("%SOURCE_PATH%\%YAML_MATLAB_DIR%") do set "YAML_MATLAB_FOLDER=%%~nxd"
        xcopy /Y /E /I "%SOURCE_PATH%\%YAML_MATLAB_DIR%" "%RELEASE_PATH%\CommonLib\!YAML_MATLAB_FOLDER!" >nul
    )
)

REM Release CommonLib - MATLAB source files (exclude test/utility scripts)
echo Copying MATLAB source files...
if not exist "%RELEASE_PATH%\CommonLib" mkdir "%RELEASE_PATH%\CommonLib"
set "EXCLUDE_FILES=autoRealSimBatchCall.m main_autoRealSim.m startVissim.m"
for %%f in ("%SOURCE_PATH%\CommonLib\*.m") do (
    set "SKIP="
    for %%e in (%EXCLUDE_FILES%) do if "%%~nxf"=="%%e" set "SKIP=1"
    if not defined SKIP copy /Y "%%f" "%RELEASE_PATH%\CommonLib\" >nul 2>&1
)
REM RealSimSocket.mexw64 is built directly to build/CommonLib/ by 6_mex_realsim_socket.ps1

REM Release CommonLib - Python TrafficLayer protocol package
echo Copying Python CommonLib files...
for %%f in ("%SOURCE_PATH%\CommonLib\*.py") do (
    copy /Y "%%f" "%RELEASE_PATH%\CommonLib\" >nul 2>&1
)

REM ...and the Python PACKAGES under CommonLib. The loop above matches FILES in
REM one directory, so every subpackage was silently dropped from the release the
REM moment it appeared: CommonLib\VirEnv with #335, CommonLib\fixs with #355,
REM CommonLib\xil with the dyno work. Such a bundle extracts cleanly and reports a
REM healthy build, then mainVirCarla dies on
REM   ModuleNotFoundError: No module named 'CommonLib.VirEnv'
REM the first time anyone runs the Python bridge from a release.
REM
REM A directory with an __init__.py is a Python package and ships; anything else
REM under CommonLib is vendored C++/MATLAB (yaml-cpp, YAMLMatlab) whose own .py
REM files must NOT ship - yaml-cpp\test alone carries ~50 googletest scripts.
REM Structural rather than a hand-kept list, because a list is what failed here:
REM it is only ever updated by whoever remembers, and twice nobody did.
echo Copying Python CommonLib packages...
for /d %%d in ("%SOURCE_PATH%\CommonLib\*") do (
    if exist "%%d\__init__.py" (
        echo   - CommonLib\%%~nxd
        xcopy /Y /E /I "%%d" "%RELEASE_PATH%\CommonLib\%%~nxd" >nul
    )
)
REM ...and templates\, which the loop above cannot see. It holds python a USER
REM COPIES rather than python FIXS imports, so it has no __init__.py and is not a
REM package - and the rule above is "is it a package", which is exactly right for
REM the case it was written for and silently wrong for this one. Shipped by name
REM because templates\ is one directory that is part of the product; the packages
REM above appear often enough that only a structural rule keeps up with them, and
REM this does not.
REM Without this the template reaches the git repo and no user: the zip is built
REM from %RELEASE_PATH%, so a directory that never lands there is absent from
REM every FIXS/ anyone fetches, with nothing failing to say so.
if exist "%SOURCE_PATH%\CommonLib\templates" (
    echo   - CommonLib\templates
    xcopy /Y /E /I "%SOURCE_PATH%\CommonLib\templates" "%RELEASE_PATH%\CommonLib\templates" >nul
)
REM ...and the FIXS Simulink block: the library, its bus dictionary and the +fixs code
REM it runs. Named files, not the folder, so tools\ and src\ stay out of the release;
REM its fixs_socket.mexw64 is built straight into build\CommonLib\matlab by step 6.
if exist "%SOURCE_PATH%\CommonLib\matlab\FIXS.slx" (
    echo   - CommonLib\matlab
    if not exist "%RELEASE_PATH%\CommonLib\matlab" mkdir "%RELEASE_PATH%\CommonLib\matlab"
    for %%f in (FIXS.slx FIXS.sldd slblocks.m README.md) do (
        copy /Y "%SOURCE_PATH%\CommonLib\matlab\%%f" "%RELEASE_PATH%\CommonLib\matlab\" >nul
    )
    xcopy /Y /E /I "%SOURCE_PATH%\CommonLib\matlab\+fixs" "%RELEASE_PATH%\CommonLib\matlab\+fixs" >nul
)
REM Drop the compiled caches /E picked up. Swept once over CommonLib rather than
REM inside the loop above: a `for /d /r` nested in a `for /d` does not fire, and
REM it silently shipped the .pyc files when it was written that way.
for /d /r "%RELEASE_PATH%\CommonLib" %%c in (__pycache__) do (
    if exist "%%c" rd /s /q "%%c"
)

REM Release CarMaker files
echo Copying CarMaker files...
if defined CARMAKER_VERSIONS (
    for %%v in (%CARMAKER_VERSIONS%) do (
        for /f "tokens=1 delims=." %%m in ("%%v") do (
            set "CM_VERSION_SAFE=%%v"
            set "CM_VERSION_SAFE=!CM_VERSION_SAFE:.=_!"

            if exist "%SOURCE_PATH%\ProprietaryFiles\CM%%m_proj\src\CarMaker.win64.exe" (
                if not exist "%RELEASE_PATH%\CarMaker\CM%%m" mkdir "%RELEASE_PATH%\CarMaker\CM%%m"
                copy /Y "%SOURCE_PATH%\ProprietaryFiles\CM%%m_proj\src\CarMaker.win64.exe" "%RELEASE_PATH%\CarMaker\CM%%m\" >nul
                copy /Y "%SOURCE_PATH%\ProprietaryFiles\CM%%m_proj\src_cm4sl\libcarmaker4sl.mexw64" "%RELEASE_PATH%\CarMaker\CM%%m\" >nul

                REM Copy corresponding dSPACE library to CarMaker folder (built to build/CommonLib/ by 5b_carmaker_dspace.ps1)
                for %%f in ("%RELEASE_PATH%\CommonLib\libRealSimDsLib_*_CM!CM_VERSION_SAFE!.a") do (
                    copy /Y "%%f" "%RELEASE_PATH%\CarMaker\CM%%m\" >nul 2>&1
                )
            )
        )
    )
) else (
    echo WARNING: CarMaker versions not configured, skipping CarMaker artifact copy
)

REM Copy CarMaker utility files
if exist "%SOURCE_PATH%\CarMaker" (
    xcopy /Y /E /I "%SOURCE_PATH%\CarMaker" "%RELEASE_PATH%\CarMaker" >nul
)

REM Release VISSIM files
echo Copying VISSIM files...
if exist "%SOURCE_PATH%\ProprietaryFiles\VISSIMserver\x64\Release\DriverModel_RealSim.dll" (
    copy /Y "%SOURCE_PATH%\ProprietaryFiles\VISSIMserver\x64\Release\DriverModel_RealSim.dll" "%RELEASE_PATH%\" >nul
)
if exist "%SOURCE_PATH%\ProprietaryFiles\VISSIMserver\x64\Release\DriverModel_RealSim_legacy.dll" (
    copy /Y "%SOURCE_PATH%\ProprietaryFiles\VISSIMserver\x64\Release\DriverModel_RealSim_legacy.dll" "%RELEASE_PATH%\" >nul
)

echo.

REM ====================================
REM Step 8: Generate BUILD_INFO.txt
REM ====================================

REM Calculate build duration
set "BUILD_END=%date% %time%"
set "BUILD_END_SECONDS=%time:~0,2%%time:~3,2%%time:~6,2%"
set /a "DURATION_SECONDS=BUILD_END_SECONDS-BUILD_START_SECONDS"
if %DURATION_SECONDS% lss 0 set /a "DURATION_SECONDS+=86400"
set /a "DURATION_MIN=DURATION_SECONDS/60"
set /a "DURATION_SEC=DURATION_SECONDS%%60"
set "BUILD_DURATION=%DURATION_MIN%m %DURATION_SEC%s"

echo [8/9] Generating BUILD_INFO.txt...
call powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0\7_build_info.ps1" -RunMode inline -BuildStartTime "%BUILD_START%" -BuildDuration "%BUILD_DURATION%"
echo.

REM ====================================
REM Step 9: Create Release Zip
REM ====================================

echo [9/9] Creating release zip...
call powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0\8_create_zip.ps1" -RunMode inline
echo.
echo ==============================
echo RealSim: Release Complete!
echo ==============================
echo Files copied to: %RELEASE_PATH%
echo Build info: %RELEASE_PATH%\BUILD_INFO.txt
echo Build logs: %RS_BUILD_LOG%
echo Build summary: %RS_BUILD_SUMMARY%
echo.
pause
exit /b 0

:failed
echo.
echo ==============================
echo RealSim: Release FAILED!
echo ==============================
echo Check logs for details:
echo   Summary: %RS_BUILD_SUMMARY%
echo   Details: %RS_BUILD_LOG%
echo.
pause
exit /b 1
