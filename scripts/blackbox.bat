@echo off
setlocal
set "PROJECT_ROOT=%~dp0.."
if not defined ISAACSIM_PATH if exist "C:\isaacsim\kit\python\python.exe" set "ISAACSIM_PATH=C:\isaacsim"
if exist "%ISAACSIM_PATH%\kit\python\python.exe" (
  set "BLACKBOX_PYTHON=%ISAACSIM_PATH%\kit\python\python.exe"
)
if not exist "%BLACKBOX_PYTHON%" (
  echo [ERROR] Isaac bundled Python absent. For pure software tests set BLACKBOX_PYTHON to an explicit Python 3.12 executable.
  exit /b 1
)
set "PYTHONPATH=%PROJECT_ROOT%\src;%PYTHONPATH%"
if "%~1"=="build" (
  "%BLACKBOX_PYTHON%" "%PROJECT_ROOT%\scripts\build_blackbox.py" --test
  if errorlevel 1 exit /b 1
  exit /b 0
)
if "%~1"=="test" (
  "%BLACKBOX_PYTHON%" "%PROJECT_ROOT%\scripts\verify_blackbox.py"
  if errorlevel 1 exit /b 1
  exit /b 0
)
"%BLACKBOX_PYTHON%" "%PROJECT_ROOT%\demo.py" %*
exit /b %ERRORLEVEL%
