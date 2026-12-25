@echo off
rem Run the short bay from its own package, even after moving the entire folder.
setlocal
pushd "%~dp0"
for %%F in (StrawberrySim.exe data\fuyang\sample\scene.json data\fuyang\sample\geometry.bin samples\demo.bin samples\demo.jsonl) do if not exist "%%F" goto missing
set "once=%~1"
if /i "%once%"=="play" goto walk
:menu
echo.
echo  Fuyang  /  6 m sample  /  UE 5.9 DX12
echo  1   Inspection walk  /  service lights, 661 frames
echo  2   Standing view  /  service lights
echo  3   Looking back  /  service lights
echo  4   All lamps  /  across the beds
echo  5   Live profile  /  661 frames
echo  6   Light controls  /  all lamps
echo  Q   Quit
choice /c 123456Q /n /m "  View [1-6,Q] > "
if errorlevel 7 goto done
if errorlevel 6 (set "view=-View=lights -FarmProfile=Gallery" & goto run)
if errorlevel 5 (set "view=-View=stroll -FarmProfile=Live -FarmReplay=demo -Paced" & goto run)
if errorlevel 4 (set "view=-View=bench -FarmProfile=Gallery" & goto run)
if errorlevel 3 (set "view=-View=return -FarmProfile=Service" & goto run)
if errorlevel 2 (set "view=-View=arrival -FarmProfile=Service" & goto run)
:walk
set "view=-View=stroll -FarmProfile=Service -FarmReplay=demo -Paced"
:run
echo  Loading the sample. The first shader startup may take a minute.
echo  Use Alt+F4 to exit. Console commands include Farm.Light L3 0.5 and Farm.Light All 1
start "" /wait "StrawberrySim.exe" -dx12 -windowed -ResX=1920 -ResY=1080 -ForceRes -NoSound -NoSplash -NoScreenMessages -Sample -Farm=fuyang -Warmup=90 "-FarmData=%CD%\data" "-Samples=%CD%\samples" %view%
if errorlevel 1 goto failed
if /i "%once%"=="play" goto done
goto menu
:missing
echo  Missing sample files. Keep Show.cmd beside the game, data and samples folders.
:failed
echo  Check StrawberrySim\Saved\Logs for details.
pause
popd
exit /b 1
:done
popd
