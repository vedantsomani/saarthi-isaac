@echo off
rem Launch the Saarthi desktop flight simulator with the project's isolated Python environment.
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
"%PY%" -m saarthi.app.main %*
exit /b %ERRORLEVEL%
