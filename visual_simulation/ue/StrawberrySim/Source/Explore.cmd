@echo off
rem Explicit menu entry, also useful to reset display settings with -ExploreDefaults.
start "" /d "%~dp0" "%~dp0StrawberrySim.exe" -Explore -dx12 -windowed -ResX=1920 -ResY=1080 -NoScreenMessages -NoSplash -NoSound -NoTrace -NoMessaging -DisablePlugins=ModelContextProtocol,UdpMessaging,TcpMessaging %*
