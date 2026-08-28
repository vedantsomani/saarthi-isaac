@echo off
setlocal
set "ROOT=%~dp0.."
if "%ISAAC_PATH%"=="" set "ISAAC_PATH=C:\isaacsim"
set "PYTHONPATH=%ROOT%\src;%ISAAC_PATH%\site"
"%ISAAC_PATH%\kit\python\python.exe" "%ROOT%\scripts\build_bennett_world.py" %*
exit /b %ERRORLEVEL%
