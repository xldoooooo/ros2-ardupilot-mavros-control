@echo off
rem Explicit menu entry, also useful to reset display settings with -ExploreDefaults.
rem UE reads the first value. An explicit viewport must precede these defaults.
start "" /d "%~dp0" "%~dp0StrawberrySim.exe" -Explore -dx12 -windowed -NoScreenMessages -NoSplash -NoSound -NoTrace -NoMessaging -DisablePlugins=ModelContextProtocol,UdpMessaging,TcpMessaging %* -ResX=1920 -ResY=1080
