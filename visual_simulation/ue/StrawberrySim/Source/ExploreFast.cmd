@echo off
rem Use fewer indirect light cache updates per frame. Leave the saved settings alone.
call "%~dp0Explore.cmd" -ExploreProbeUpdates=32 %*
