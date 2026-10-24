@echo off
setlocal
set "PROJECT_ROOT=%~dp0.."
if not defined ISAACSIM_PATH if exist "C:\isaacsim\kit\python\python.exe" set "ISAACSIM_PATH=C:\isaacsim"
if not exist "%ISAACSIM_PATH%\kit\python\python.exe" exit /b 2
call "%~dp0isaac_runtime_env.bat"
"%ISAACSIM_PATH%\kit\python\python.exe" "%~dp0run_factory_loop.py" %*
exit /b %ERRORLEVEL%
