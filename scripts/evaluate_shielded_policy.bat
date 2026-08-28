@echo off
setlocal
set "ROOT=%~dp0.."
if "%ISAAC_PATH%"=="" set "ISAAC_PATH=C:\isaacsim"
set "PYTHONPATH=%ROOT%\src;%ISAAC_PATH%\site"
if "%CARB_APP_PATH%"=="" set "CARB_APP_PATH=%ISAAC_PATH%\kit"
if "%EXP_PATH%"=="" set "EXP_PATH=%ISAAC_PATH%\apps"
set "OMNI_KIT_ACCEPT_EULA=YES"
"%ISAAC_PATH%\kit\python\python.exe" "%ROOT%\scripts\evaluate_shielded_policy.py" %*
exit /b %ERRORLEVEL%
