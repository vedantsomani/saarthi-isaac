@echo off
rem CSET302 automata simulator: opens http://127.0.0.1:8765/ in the browser.
setlocal
for %%I in ("%~dp0..") do set "PROJECT_ROOT=%%~fI"
set "PY=%PROJECT_ROOT%\.venv-sim\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
set "PYTHONPATH=%PROJECT_ROOT%\src;%PYTHONPATH%"
set "PYTHONIOENCODING=utf-8"
"%PY%" -m saarthi.tocsim %*
exit /b %ERRORLEVEL%
