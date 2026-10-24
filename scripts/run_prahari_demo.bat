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
set "PRAHARI_LAUNCH_TOKEN=%RANDOM%%RANDOM%%RANDOM%%RANDOM%"
set "PRAHARI_LAUNCH_RECEIPT=%PROJECT_ROOT%\logs\professor_demo\_launcher_receipt_%PRAHARI_LAUNCH_TOKEN%.json"
"%ISAACSIM_PATH%\kit\python\python.exe" "%PROJECT_ROOT%\scripts\run_professor_demo.py" %*
set "PRAHARI_PYTHON_EXIT=%ERRORLEVEL%"
if not exist "%PRAHARI_LAUNCH_RECEIPT%" (
  echo [ERROR] PRAHARI runner terminated without a completion receipt.
  exit /b 3
)
exit /b %PRAHARI_PYTHON_EXIT%
