@echo off
call "%~dp0ExploreHardware.cmd" -FarmNanitePlants -ExploreGrid32 -FarmAsyncBuild -SiteMotionBatch=1 -FarmAdaptiveLighting %*
