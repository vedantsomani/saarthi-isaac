@echo off
rem Fly the Saarthi simulator with the Unreal Engine 5 view (builds the level on first use).
rem   scripts\saarthi_unreal.bat [--world test_range^|bennett^|indoor] [--quality epic^|cinematic^|high^|performance]
setlocal
for %%I in ("%~dp0..") do set "PROJECT_ROOT=%%~fI"
set "PY=%PROJECT_ROOT%\.venv-sim\Scripts\python.exe"
if not exist "%PY%" (
  echo [ERROR] .venv-sim not found. Run scripts\setup_sim.bat first.
  exit /b 2
)
if not exist "%PROJECT_ROOT%\firmware\build\fc.dll" (
  "%PY%" "%PROJECT_ROOT%\scripts\build_firmware.py" || exit /b 3
)
set "PYTHONPATH=%PROJECT_ROOT%\src;%PYTHONPATH%"
set "WORLD=test_range"
:scan
if "%~1"=="" goto run
if /i "%~1"=="--world" set "WORLD=%~2"
shift
goto scan
:run
if not exist "%PROJECT_ROOT%\unreal\SaarthiUE\Content\Saarthi\Maps\Saarthi_%WORLD%.umap" (
  echo Building the Unreal level for %WORLD% ^(first time only, a few minutes^) ...
  "%PY%" "%PROJECT_ROOT%\scripts\ue_build.py" --world %WORLD% || exit /b 4
)
"%PY%" "%PROJECT_ROOT%\scripts\saarthi_unreal.py" %*
exit /b %ERRORLEVEL%
