@echo off
setlocal
set "PROJECT_ROOT=%~dp0.."
if not defined ISAACSIM_PATH if exist "C:\isaacsim\kit\python\python.exe" set "ISAACSIM_PATH=C:\isaacsim"
if not exist "%ISAACSIM_PATH%\kit\python\python.exe" (
  echo [ERROR] Isaac Sim missing. Set ISAACSIM_PATH to its installation directory.
  exit /b 1
)
set "PYTHONPATH=%PROJECT_ROOT%\src;%ISAACSIM_PATH%\site;%PYTHONPATH%"
set "CARB_APP_PATH=%ISAACSIM_PATH%\kit"
set "ISAAC_PATH=%ISAACSIM_PATH%"
set "EXP_PATH=%ISAACSIM_PATH%\apps"
set "OMNI_KIT_ACCEPT_EULA=YES"
call "%~dp0isaac_runtime_env.bat"
set "BLACKBOX_ISAAC_RECEIPT=%PROJECT_ROOT%\logs\_blackbox_isaac_receipt_%RANDOM%%RANDOM%%RANDOM%.json"
"%ISAACSIM_PATH%\kit\python\python.exe" "%PROJECT_ROOT%\scripts\build_blackbox.py"
if errorlevel 1 exit /b %ERRORLEVEL%
"%ISAACSIM_PATH%\kit\python\python.exe" "%PROJECT_ROOT%\scripts\run_blackbox_isaac.py" %*
if not exist "%BLACKBOX_ISAAC_RECEIPT%" (
  echo [ERROR] Blackbox runner terminated without a completion receipt.
  exit /b 3
)
"%ISAACSIM_PATH%\kit\python\python.exe" -c "import json,os,sys; r=json.load(open(os.environ['BLACKBOX_ISAAC_RECEIPT'])); print('BLACKBOX_INTEGRATION_RESULT',r); sys.exit(r['exit_code'] if not r['passed'] else 0)"
exit /b %ERRORLEVEL%
