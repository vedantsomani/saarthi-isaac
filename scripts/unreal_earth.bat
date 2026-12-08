@echo off
setlocal
for %%I in ("%~dp0..") do set "PROJECT_ROOT=%%~fI"
if not defined ISAACSIM_PATH set "ISAACSIM_PATH=C:\isaacsim"
if not exist "%ISAACSIM_PATH%\kit\python\python.exe" (
  echo [ERROR] Set ISAACSIM_PATH to your Isaac installation.
  exit /b 2
)
call "%PROJECT_ROOT%\scripts\isaac_runtime_env.bat"
"%ISAACSIM_PATH%\kit\python\python.exe" "%PROJECT_ROOT%\scripts\unreal_earth.py" %*
exit /b %ERRORLEVEL%
