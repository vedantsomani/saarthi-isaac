@echo off
rem Source this after PROJECT_ROOT and ISAACSIM_PATH have been resolved.
rem Use the CUDA runtime already shipped by this Isaac installation.
if exist "%ISAACSIM_PATH%\extsDeprecated\omni.isaac.ml_archive\pip_prebundle\torch\__init__.py" set "PYTHONPATH=%ISAACSIM_PATH%\extsDeprecated\omni.isaac.ml_archive\pip_prebundle;%PYTHONPATH%"
if exist "%ISAACSIM_PATH%\exts\isaacsim.pip.newton\pip_prebundle\warp\__init__.py" set "PYTHONPATH=%ISAACSIM_PATH%\exts\isaacsim.pip.newton\pip_prebundle;%PYTHONPATH%"
for /d %%W in ("%ISAACSIM_PATH%\extscache\omni.warp.core-*") do if exist "%%W\warp\__init__.py" set "PYTHONPATH=%%W;%PYTHONPATH%"
set "PYTHONPATH=%PROJECT_ROOT%\src;%ISAACSIM_PATH%\site;%PYTHONPATH%"
set "CARB_APP_PATH=%ISAACSIM_PATH%\kit"
set "ISAAC_PATH=%ISAACSIM_PATH%"
set "EXP_PATH=%ISAACSIM_PATH%\apps"
set "OMNI_KIT_ACCEPT_EULA=YES"
if exist "%ISAACSIM_PATH%\apps\isaacsim.exp.base.python.kit" set "SAARTHI_ISAAC_EXPERIENCE=%ISAACSIM_PATH%\apps\isaacsim.exp.base.python.kit"
