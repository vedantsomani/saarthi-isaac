@echo off
rem One-time setup of the Saarthi desktop simulator from a clean checkout (Windows x64).
rem Uses Isaac Sim's bundled Python 3.12 when present (no dependency on global PATH),
rem otherwise SAARTHI_PYTHON (any CPython 3.12 x64). Creates .venv-sim, installs the pinned
rem lockfile, builds the firmware library and runs the fast pure tests.
setlocal
for %%I in ("%~dp0..") do set "PROJECT_ROOT=%%~fI"
if not defined SAARTHI_PYTHON if exist "C:\isaacsim\kit\python\python.exe" set "SAARTHI_PYTHON=C:\isaacsim\kit\python\python.exe"
if not defined SAARTHI_PYTHON (
  echo [ERROR] Set SAARTHI_PYTHON to a CPython 3.12 x64 interpreter.
  exit /b 2
)
if not exist "%PROJECT_ROOT%\.venv-sim\Scripts\python.exe" (
  "%SAARTHI_PYTHON%" -m venv "%PROJECT_ROOT%\.venv-sim" || exit /b 3
)
set "PY=%PROJECT_ROOT%\.venv-sim\Scripts\python.exe"
rem Ask Windows to run the simulator's interpreters on the high-performance (discrete) GPU.
rem Per-user, per-executable setting; skip with SAARTHI_SKIP_GPU_PREF=1. Revert: reg delete ... /v "<exe>" /f
if not defined SAARTHI_SKIP_GPU_PREF (
  reg add "HKCU\Software\Microsoft\DirectX\UserGpuPreferences" /v "%PY%" /t REG_SZ /d "GpuPreference=2;" /f >nul
  reg add "HKCU\Software\Microsoft\DirectX\UserGpuPreferences" /v "%SAARTHI_PYTHON%" /t REG_SZ /d "GpuPreference=2;" /f >nul
  echo GPU preference set to high performance for the simulator interpreters.
)
"%PY%" -m pip install --disable-pip-version-check -r "%PROJECT_ROOT%\requirements-sim.lock" || exit /b 4
"%PY%" "%PROJECT_ROOT%\scripts\build_firmware.py" --test || exit /b 5
set "PYTHONPATH=%PROJECT_ROOT%\src"
"%PY%" -m pytest -q -p no:cacheprovider "%PROJECT_ROOT%\tests\simcore\test_core.py" || exit /b 6
echo.
echo Setup complete. Launch with scripts\saarthi_sim.bat
echo Optional: point SAARTHI_VAJRA_PATH, or key "vajra" in configs\local\paths.yaml, at your VAJRA checkout.
echo Without it the Network panel reports VAJRA as BLOCKED and everything else still runs.
exit /b 0
