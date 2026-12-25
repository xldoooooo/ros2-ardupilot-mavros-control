@echo off
rem HZ desktop only. Keep the DXGI swap chain visible for the whole measured pass.
setlocal
set "archive=@ARCHIVE@"
set "runner=F:\UE\Projects\StrawberrySim\Source\run.ps1"
if not exist "%runner%" goto missing
if not exist "%~dp0StrawberrySim.exe" goto missing
echo Keep this window and the game visible until the second flight ends.
powershell.exe -NoProfile -Command "& '%runner%' -Name ('window-%archive%-' + (Get-Date -Format yyyyMMdd-HHmmss)) -Game '%archive%' -Window -Measure -Options @('-FarmReplay=demo','-View=follow','-Detail','-FarmProfile=Live','-DesktopTrace','-FarmTiming','-Prime','-Warmup=90','-ForceRes','-NoScreenMessages')"
if errorlevel 1 echo Measurement failed. See F:\UE\Benchmarks\Task8 for details.
pause
exit /b
:missing
echo Run TestWindow.cmd beside the archived game on the HZ desktop.
pause
exit /b 1
