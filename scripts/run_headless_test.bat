@echo off
setlocal
set "PROJECT_ROOT=%~dp0.."
if not defined ISAACSIM_PATH if exist "C:\isaacsim\kit\python\python.exe" set "ISAACSIM_PATH=C:\isaacsim"
if not exist "%ISAACSIM_PATH%\kit\python\python.exe" (
  echo [ERROR] Isaac Sim not found. Set ISAACSIM_PATH to the Isaac Sim 6.0.1 directory.
  exit /b 1
)
set "PYTHONPATH=%PROJECT_ROOT%\src;%ISAACSIM_PATH%\site;%PYTHONPATH%"
set "CARB_APP_PATH=%ISAACSIM_PATH%\kit"
set "ISAAC_PATH=%ISAACSIM_PATH%"
set "EXP_PATH=%ISAACSIM_PATH%\apps"
set "OMNI_KIT_ACCEPT_EULA=YES"
call "%~dp0isaac_runtime_env.bat"
"%ISAACSIM_PATH%\kit\python\python.exe" -m pytest -q "%PROJECT_ROOT%\tests" -m "not isaacsim"
if errorlevel 1 exit /b %ERRORLEVEL%
"%ISAACSIM_PATH%\kit\python\python.exe" "%PROJECT_ROOT%\scripts\smoke_test.py" --viz none
if errorlevel 1 exit /b %ERRORLEVEL%
"%ISAACSIM_PATH%\kit\python\python.exe" "%PROJECT_ROOT%\scripts\run_demo.py" --viz none --run-id headless_acceptance %*
exit /b %ERRORLEVEL%

