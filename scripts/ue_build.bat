@echo off
setlocal
for %%I in ("%~dp0..") do set "PROJECT_ROOT=%%~fI"
set "PY=%PROJECT_ROOT%\.venv-sim\Scripts\python.exe"
if not exist "%PY%" (
  echo [ERROR] Run scripts\setup_sim.bat first.
  exit /b 2
)
set "PYTHONPATH=%PROJECT_ROOT%\src;%PYTHONPATH%"
"%PY%" "%PROJECT_ROOT%\scripts\ue_build.py" %*
exit /b %ERRORLEVEL%
