@echo off
setlocal

set "PROJECT_ROOT=%~dp0.."
if not defined ISAACSIM_PATH if exist "C:\isaacsim\kit\python\python.exe" set "ISAACSIM_PATH=C:\isaacsim"
if not exist "%ISAACSIM_PATH%\kit\python\python.exe" (
  echo [ERROR] Isaac Sim not found. Set ISAACSIM_PATH to the Isaac Sim 6.0.1 directory.
  exit /b 1
)

if "%~1"=="" goto :usage
set "STAGE=%~1"

set "PYTHONPATH=%PROJECT_ROOT%\src;%ISAACSIM_PATH%\site;%PYTHONPATH%"
set "CARB_APP_PATH=%ISAACSIM_PATH%\kit"
set "ISAAC_PATH=%ISAACSIM_PATH%"
set "EXP_PATH=%ISAACSIM_PATH%\apps"
set "OMNI_KIT_ACCEPT_EULA=YES"
call "%~dp0isaac_runtime_env.bat"

if /I "%STAGE%"=="pure" goto :pure
if /I "%STAGE%"=="smoke" goto :smoke
if /I "%STAGE%"=="mission" goto :mission
if /I "%STAGE%"=="all" goto :all
echo [ERROR] Unknown stage: %STAGE%
goto :usage

:pure
"%ISAACSIM_PATH%\kit\python\python.exe" -m pytest -q "%PROJECT_ROOT%\tests" -m "not isaacsim" -p no:cacheprovider --basetemp "%PROJECT_ROOT%\logs\pytest_regression"
exit /b %ERRORLEVEL%

:smoke
"%ISAACSIM_PATH%\kit\python\python.exe" "%PROJECT_ROOT%\scripts\smoke_test.py" --viz none %2 %3 %4 %5 %6 %7 %8 %9
exit /b %ERRORLEVEL%

:mission
"%ISAACSIM_PATH%\kit\python\python.exe" "%PROJECT_ROOT%\scripts\run_demo.py" --viz none %2 %3 %4 %5 %6 %7 %8 %9
exit /b %ERRORLEVEL%

:all
"%ISAACSIM_PATH%\kit\python\python.exe" -m pytest -q "%PROJECT_ROOT%\tests" -m "not isaacsim" -p no:cacheprovider --basetemp "%PROJECT_ROOT%\logs\pytest_regression"
if errorlevel 1 exit /b %ERRORLEVEL%
"%ISAACSIM_PATH%\kit\python\python.exe" "%PROJECT_ROOT%\scripts\smoke_test.py" --viz none
if errorlevel 1 exit /b %ERRORLEVEL%
"%ISAACSIM_PATH%\kit\python\python.exe" "%PROJECT_ROOT%\scripts\run_demo.py" --viz none %2 %3 %4 %5 %6 %7 %8 %9
exit /b %ERRORLEVEL%

:usage
echo Usage: scripts\run_v01_regression.bat ^<pure^|smoke^|mission^|all^> [stage arguments]
echo.
echo Run smoke and mission as separate explicitly requested integration stages unless
echo the complete all-stage regression was requested.
exit /b 2
