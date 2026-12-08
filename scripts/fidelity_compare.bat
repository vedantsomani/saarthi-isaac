@echo off
rem Compare the baseline and realistic physics-fidelity profiles on one scenario (docs/sim/FIDELITY.md).
rem Usage: scripts\fidelity_compare.bat [configs\sim\scenarios\<name>.yaml] [--seed N]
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
if "%~1"=="" (
  "%PY%" "%PROJECT_ROOT%\scripts\fidelity_compare.py" "%PROJECT_ROOT%\configs\sim\scenarios\realistic_route.yaml"
) else (
  "%PY%" "%PROJECT_ROOT%\scripts\fidelity_compare.py" %*
)
exit /b %ERRORLEVEL%
