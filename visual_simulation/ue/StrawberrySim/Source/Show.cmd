@echo off
rem Place next to the packaged game. Prefer portable data over HZ's source directories.
setlocal
pushd "%~dp0"
set "data=F:\UE\Benchmarks\Task8\data"
set "samples=F:\UE\Task8\samples"
if exist "data\fuyang\scene.json" set "data=%CD%\data"
if exist "samples\demo.jsonl" set "samples=%CD%\samples"
if not exist "StrawberrySim.exe" goto missing
if not exist "%data%\fuyang\scene.json" goto missing
:menu
echo.
echo  Strawberry Farm  /  UE 5.9   DX12
echo  1   Hover and fly-by  /  11 seconds
echo  2   Ten inspection stops  /  218 seconds
echo  3   Fruit detail
echo  4   Aircraft
echo  5   Fuyang aisle
echo  6   Jiande aisle
echo  Q   Quit
choice /c 123456Q /n /m "  View [1-6,Q] > "
if errorlevel 7 goto done
if errorlevel 6 (set "view=-Farm=jiande -View=aisle" & goto play)
if errorlevel 5 (set "view=-View=aisle" & goto play)
if errorlevel 4 (set "view=-View=drone" & goto play)
if errorlevel 3 (set "view=-View=berries" & goto play)
if errorlevel 2 (set "view=-FarmReplay=flight -Paced" & goto play)
set "view=-FarmReplay=demo -Paced"
:play
echo  Close the viewer with Alt+F4 to return to the menu.
"StrawberrySim.exe" -dx12 -windowed -ResX=1920 -ResY=1080 -NoSound -NoSplash -Temporal -Baked -Detail -AisleShadows "-FarmData=%data%" "-Samples=%samples%" -ExecCmds="t.MaxFPS 60" %view%
if errorlevel 1 echo  Viewer failed. Check the data directory and the game log.
goto menu
:missing
echo  Keep Show.cmd beside the packaged StrawberrySim.exe and the data directory.
pause
:done
popd
