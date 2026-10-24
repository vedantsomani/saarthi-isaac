@echo off
setlocal
call "%~dp0preview_world.bat" --scene bennett --window --interactive --view campus --resolution 1080p %*
exit /b %ERRORLEVEL%
