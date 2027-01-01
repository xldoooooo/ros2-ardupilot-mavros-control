@echo off
rem Optional HZ observer. The station owns the loopback tunnel.
setlocal
powershell.exe -NoProfile -File "@SOURCE@\TwinObserver.ps1" -Runs "@RUNS@" -Game "@ARCHIVE@"
if errorlevel 1 pause
