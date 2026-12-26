@echo off
rem Local A03 reference view. F3 returns to the free camera's starting position.
call "%~dp0Explore.cmd" -ExploreDefaults -SiteMaximum -Airframe=04 -ExploreRealtime -ExploreAisle %*
