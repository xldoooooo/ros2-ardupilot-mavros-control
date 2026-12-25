# One HZ build or capture. Inputs are read-only outside StrawberrySim and Task8.
param(
    [Parameter(Mandatory)][ValidatePattern('^[A-Za-z0-9_-]+$')][string]$Name,
    [switch]$Build, [switch]$Materials, [switch]$Capture,
    [ValidateSet("Linux","Win64")][string]$Package,
    [ValidatePattern('^[A-Za-z0-9_-]+$')][string]$Game,
    [string[]]$Options = @()
)
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
$Project = (Resolve-Path "$PSScriptRoot\..").Path
$Engine = 'F:\Epic Games\UE_5.9\Engine'
$Runs = 'F:\UE\Benchmarks\Task8'
$Output = Join-Path $Runs $Name
$App = "$Engine\Binaries\Win64\UnrealEditor-Cmd.exe"
$File = "$Project\StrawberrySim.uproject"
New-Item -ItemType Directory $Output | Out-Null

# Incremental UBT also detects a source change following an unsuccessful compile.
if ($Build -or $Materials -or $Capture) {
    $BuildArgs = @('StrawberrySimEditor', 'Win64', 'Development', "-Project=$File",
        '-CompilerVersion=14.50.35737', '-NoHotReloadFromIDE', '-WaitMutex', "-Log=$Output\ubt.txt")
    & "$Engine\Build\BatchFiles\Build.bat" @BuildArgs | Tee-Object "$Output\build.txt"
    Set-Content "$Output\build.rc" $LASTEXITCODE
    if ($LASTEXITCODE) {exit $LASTEXITCODE}
}

# RenderOffscreen keeps the actual D3D12 device even in the SSH session.
function Invoke-Viewer([string]$Stage, [string[]]$Flags) {
    $ArgsList = @($File, '-unattended', '-NoSplash', '-NoSound', '-NoP4', '-dx12', '-RenderOffscreen',
        '-NoLoadingScreen', '-stdout', '-FullStdOutLogOutput', "-abslog=$Output\$Stage.log",
        '-NoLiveCoding', '-NoMessaging', '-NoTrace', '-DisablePlugins=ModelContextProtocol,UdpMessaging,TcpMessaging')
    & $App @ArgsList @Flags > "$Output\$Stage-stdout.log"
    $Code = $LASTEXITCODE
    Set-Content "$Output\$Stage.rc" $Code
    Get-Content "$Output\$Stage.log" -Tail 6
    if ($Code) {exit $Code}
}
if ($Materials) {
    Invoke-Viewer 'materials' @('-run=pythonscript', '-AllowCommandletRendering', "-script=$Project\Content\Python\farm_material.py")
}
if ($Capture -or $Game) {
    $Render = @('-windowed', '-ResX=1920', '-ResY=1080', "-FarmData=$Runs\data",
        '-Samples=F:\UE\Task8\samples', "-FarmOutput=$Output") + $Options
    if ($Game) {
        $Exe = "$Runs\dist\$Game\Windows\StrawberrySim\Binaries\Win64\StrawberrySim.exe"
        $Render += @('-dx12', '-RenderOffscreen', '-unattended', '-NoSound', '-NoSplash', '-NoMessaging',
            '-NoTrace', '-DisablePlugins=ModelContextProtocol,UdpMessaging,TcpMessaging', "-abslog=$Output\render.log")
    } else {
        $Render = @('-game') + $Render
    }
    $Render | Out-File -Encoding utf8 "$Output\options.txt"
    if ($Game) {
        # GUI programs detach from ordinary PowerShell pipelines in a remote session.
        $Process = Start-Process -FilePath $Exe -ArgumentList $Render -PassThru -Wait -WorkingDirectory (Split-Path $Exe)
        Set-Content "$Output\render.rc" $Process.ExitCode
        if ($Process.ExitCode) {exit $Process.ExitCode}
    } else {
        Invoke-Viewer 'render' $Render
    }
}
if ($Package) {
    $Destination = Join-Path "$Runs\dist" $Name
    if (Test-Path $Destination) {throw 'Archive already exists'}
    $Cook = @('BuildCookRun', "-project=$File", '-nop4', "-platform=$Package", '-clientconfig=Development',
        '-map=/Engine/Maps/Entry', '-build', '-cook', '-pak', '-stage', '-archive', "-archivedirectory=$Destination",
        '-nodebuginfo', '-unattended', '-utf8output')
    if ($Package -eq 'Win64') { $Cook += '-ubtargs=-CompilerVersion=14.50.35737' }
    & "$Engine\Build\BatchFiles\RunUAT.bat" @Cook > "$Output\package.log"
    $Code = $LASTEXITCODE
    Set-Content "$Output\package.rc" $Code
    Get-Content "$Output\package.log" -Tail 10
    if ($Code) {exit $Code}
    if ($Package -eq 'Win64') {
        Copy-Item "$Project\Source\Show.cmd" "$Destination\Windows\Show.cmd"
    }
    # Transfer only the staged game. Each architecture uses its native product.
    tar -cf "$Output\$Package.tar" -C $Destination .
    if ($LASTEXITCODE) {exit $LASTEXITCODE}
}
exit 0
