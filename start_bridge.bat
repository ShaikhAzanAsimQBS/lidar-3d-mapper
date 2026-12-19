@echo off
REM Starts the lidar -> phone bridge. Keep this window open while scanning.
set ADB_LIBUSB=0
set PATH=%LOCALAPPDATA%\Android\Sdk\platform-tools;%PATH%
python "%~dp0bridge\lidar_bridge.py" %*
pause
