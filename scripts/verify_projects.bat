@echo off
setlocal
set "PROJECT_ROOT=%~dp0.."
if not defined ISAACSIM_PATH if exist "C:\isaacsim\kit\python\python.exe" set "ISAACSIM_PATH=C:\isaacsim"
if not defined PROJECTS_PYTHON if exist "%ISAACSIM_PATH%\kit\python\python.exe" set "PROJECTS_PYTHON=%ISAACSIM_PATH%\kit\python\python.exe"
if not defined PROJECTS_PYTHON if exist "%PROJECT_ROOT%\.venv-blackbox\Scripts\python.exe" set "PROJECTS_PYTHON=%PROJECT_ROOT%\.venv-blackbox\Scripts\python.exe"
if not exist "%PROJECTS_PYTHON%" (
  echo [ERROR] Install Isaac bundled Python or set PROJECTS_PYTHON to an explicit Python 3.12 executable for pure verification.
  exit /b 2
)
set "PYTHONPATH=%PROJECT_ROOT%\src;%PYTHONPATH%"
"%PROJECTS_PYTHON%" "%PROJECT_ROOT%\scripts\verify_projects.py" %*
exit /b %ERRORLEVEL%
