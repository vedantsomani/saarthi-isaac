@echo off
setlocal
set "SAARTHI_ROOT=%~dp0.."
set "SAARTHI_PYTHON=C:\isaacsim\kit\python\python.exe"
if not exist "%SAARTHI_PYTHON%" (
    echo Isaac Sim bundled Python not found: %SAARTHI_PYTHON%
    exit /b 2
)
set "PYTHONPATH=%SAARTHI_ROOT%\src;%PYTHONPATH%"
"%SAARTHI_PYTHON%" "%SAARTHI_ROOT%\scripts\verify_embedded_monitor.py" %*
exit /b %ERRORLEVEL%
