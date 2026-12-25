@echo off
rem Place next to the packaged game. Prefer portable data over HZ's source directories.
setlocal
pushd "%~dp0"
set "data=F:\UE\Benchmarks\Task8\data"
set "samples=F:\UE\Task8\samples"
if exist "data\fuyang\detail\scene.json" set "data=%CD%\data"
if exist "samples\demo.jsonl" set "samples=%CD%\samples"
if not exist "StrawberrySim.exe" goto missing
if not exist "%data%\fuyang\detail\scene.json" goto missing
:menu
echo.
echo  Strawberry Farm  /  UE 5.9   DX12   1920 x 1080
echo.
echo  Walking height                  Lighting and equipment
echo  1   Service lights  /  661 frames      6   Jiande aisle
echo  2   All lights on              7   Drone assembly
echo  3   Side of the beds            8   LED dimmers
echo  4   Looking back                9   Fruit and leaves
echo  5   Arriving at the rack
echo.
echo  Live
echo  A   Hover and fly-by  /  11 s
echo  B   Ten stops  /  218 s
echo  C   Camera orbit  /  11 s
echo  D   Walk the aisle  /  11 s
echo  Q   Quit
choice /c 123456789ABCDQ /n /m "  View [1-9,A-D,Q] > "
if errorlevel 14 goto done
if errorlevel 13 (set "view=-FarmReplay=demo -View=stroll" & goto live)
if errorlevel 12 (set "view=-FarmReplay=demo -View=orbit" & goto live)
if errorlevel 11 (set "view=-FarmReplay=flight" & goto live)
if errorlevel 10 (set "view=-FarmReplay=demo" & goto live)
if errorlevel 9 (set "view=-View=fruitrow" & goto gallery)
if errorlevel 8 (set "view=-View=lights" & goto gallery)
if errorlevel 7 (set "view=-View=drone" & goto gallery)
if errorlevel 6 (set "view=-Farm=jiande -View=aisle" & goto gallery)
if errorlevel 5 (set "view=-View=arrival" & goto gallery)
if errorlevel 4 (set "view=-View=return" & goto gallery)
if errorlevel 3 (set "view=-View=bench" & goto gallery)
if errorlevel 2 (set "view=-View=walk" & goto gallery)
set "view=-FarmProfile=Service -FarmReplay=demo -View=stroll -Paced"
goto play
:live
set "view=-FarmProfile=Live -Paced %view%"
goto play
:gallery
set "view=-FarmProfile=Gallery %view%"
:play
echo  Open the UE console with the tilde key. Try Farm.Light R3 0.35 or Farm.Light All 1
echo  Close the viewer with Alt+F4 to return to the menu.
"StrawberrySim.exe" -dx12 -windowed -ResX=1920 -ResY=1080 -NoSound -NoSplash -NoScreenMessages -Detail "-FarmData=%data%" "-Samples=%samples%" %view%
if errorlevel 1 echo  Viewer failed. Check the data directory and the game log.
goto menu
:missing
echo  Keep Show.cmd beside the packaged StrawberrySim.exe and the data directory.
pause
:done
popd
