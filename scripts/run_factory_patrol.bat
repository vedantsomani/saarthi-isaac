@echo off
setlocal
set "PROJECT_ROOT=%~dp0.."
if not defined ISAACSIM_PATH if exist "C:\isaacsim\kit\python\python.exe" set "ISAACSIM_PATH=C:\isaacsim"
if not exist "%ISAACSIM_PATH%\kit\python\python.exe" (
  echo [ERROR] Isaac Sim not found. Set ISAACSIM_PATH to the Isaac Sim directory.
  exit /b 2
)
set "OMNI_KIT_ACCEPT_EULA=YES"
call "%~dp0isaac_runtime_env.bat"
"%ISAACSIM_PATH%\kit\python\python.exe" "%~dp0run_factory_patrol.py" %*
exit /b %ERRORLEVEL%
