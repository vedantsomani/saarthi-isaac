@echo off
setlocal EnableExtensions
set "ROOT=%~dp0.."
set "ISAAC_PYTHON=C:\isaacsim\kit\python\python.exe"
if not exist "%ISAAC_PYTHON%" (
  echo Isaac Sim bundled Python was not found at "%ISAAC_PYTHON%".
  exit /b 2
)
set "PYTHONPATH=%ROOT%\src;C:\isaacsim\site;%PYTHONPATH%"
set "CARB_APP_PATH=C:\isaacsim\kit"
set "ISAAC_PATH=C:\isaacsim"
set "EXP_PATH=C:\isaacsim\apps"
set "OMNI_KIT_ACCEPT_EULA=YES"
"%ISAAC_PYTHON%" "%ROOT%\scripts\run_rl_env_benchmark.py" %*
exit /b %ERRORLEVEL%
