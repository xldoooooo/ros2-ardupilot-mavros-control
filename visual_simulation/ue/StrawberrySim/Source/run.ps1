# One HZ build or capture. Different checkouts can use independent data and run roots.
param(
    [Parameter(Mandatory)][ValidatePattern('^[A-Za-z0-9_-]+$')][string]$Name,
    [switch]$Build, [switch]$Materials, [switch]$Capture, [switch]$Preflight,
    [switch]$Measure, [switch]$Window, [switch]$LinuxShipping, [switch]$WinShipping,
    [switch]$PlantCache, [switch]$WinDevelopment,
    [ValidateSet("Linux","Win64")][string]$Package,
    [ValidatePattern('^[A-Za-z0-9_-]+$')][string]$Game,
    [string[]]$Options = @(),
    [ValidateNotNullOrEmpty()][string]$Runs = 'F:\UE\Benchmarks\Task8'
)
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
if ($WinDevelopment -and ($Package -ne 'Win64' -or $WinShipping)) {
    throw 'Use -WinDevelopment with -Package Win64 and without -WinShipping'
}
$Project = (Resolve-Path "$PSScriptRoot\..").Path
$Engine = 'F:\Epic Games\UE_5.9\Engine'
$Runs = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Runs)
$Output = Join-Path $Runs $Name
$App = "$Engine\Binaries\Win64\UnrealEditor-Cmd.exe"
$File = "$Project\StrawberrySim.uproject"
# Reserve on the real output and build drives before creating a run or invoking UE.
$Guard = Join-Path $PSScriptRoot 'storage_guard.py'
$Python = 'F:\UE\Workspace\Env9\Scripts\python.exe'
$Token = [guid]::NewGuid().ToString('N')
$Params = @{}
foreach ($Opt in $Options) {
    if ($Opt -match '^-(\w+)=(.*)$' -and !$Params.ContainsKey($Matches[1])) {
        $Params[$Matches[1]] = $Matches[2]
    }
}
# Cover logs, rendered RGBA images and the staged game alongside its transfer archive.
$Bytes = 256MB
if ($Capture -or $Game) {
    $Width = if ($Params.ResX) { [long]$Params.ResX } else { 1920 }
    $Height = if ($Params.ResY) { [long]$Params.ResY } else { 1080 }
    $Images = [math]::Max(1L, [long]$Params.SiteViews)
    if ($Options -contains '-LabCheck') { $Images += 26 }
    if ($Options -contains '-TwinCheck' -and $Options -notcontains '-TwinNoShots') { $Images += 12 }
    if ($Params.RefBatch) { $Images += @(Get-Content -LiteralPath $Params.RefBatch).Count }
    if ($Params.Shots) { $Images += $Params.Shots.Split('+').Count }
    if ($Params.SaveEvery) {
        $Images += [math]::Ceiling([long]$Params.RunFrames / [math]::Max(1L, [long]$Params.SaveEvery))
    }
    if ($Params.BenchCaptureFPS) {
        $Seconds = if ($Params.BenchDuration) { [double]$Params.BenchDuration } else { 68 }
        $Images += [math]::Ceiling($Seconds * [long]$Params.BenchCaptureFPS)
    }
    $Bytes += [long]($Width * $Height * 4 * $Images)
}
if ($Package) {
    # Development binaries can be much larger than Shipping. Include full site data twice.
    $GameBytes = 8GB
    $PackageData = "$Runs\data"
    # Reuse a verified data tree as input across benchmark builds. Size and
    # stage the same source, even when its parent is a previous Win64 package.
    if ($Package -eq 'Win64' -and $Params.ContainsKey('FarmData')) {
        $PackageData = (Get-Item -LiteralPath $Params.FarmData -ErrorAction Stop).FullName
        if (!(Test-Path -LiteralPath $PackageData -PathType Container)) { throw 'FarmData must be a directory.' }
    }
    if ($Options -contains '-Sites') {
        $GameBytes += (Get-ChildItem -LiteralPath $PackageData -File -Recurse |
            Measure-Object -Property Length -Sum).Sum
    }
    $Bytes += 2 * $GameBytes
}
$Budget = @('--write', $Output, [string]$Bytes)
if ($Options -match '^-FarmBakePlants\b') { throw 'Use -PlantCache for a reserved plant bake.' }
if ($PlantCache) {
    $Link = $null
    $Assets = @()
    $Cache = Join-Path $Runs 'PlantCache-v3'
    $Mount = Join-Path $Project 'Content\Farm\PlantCache'
    if ($Game -or !($Capture -xor ($Package -eq 'Win64')) -or
        ($Capture -and $Options -notcontains '-FarmNanitePlants')) {
        throw 'PlantCache requires -Capture with -FarmNanitePlants, or -Package Win64.'
    }
    if ($Output -eq $Cache -or (Test-Path -LiteralPath $Mount)) { throw 'PlantCache path in use' }
    if (Test-Path -LiteralPath $Cache) {
        $Item = Get-Item -LiteralPath $Cache -Force
        if (!$Item.PSIsContainer -or $Item.LinkType) { throw 'Invalid plant cache directory' }
        $Assets = @(Get-ChildItem -LiteralPath $Cache -Force)
        foreach ($Asset in $Assets) {
            if ($Asset.PSIsContainer -or $Asset.LinkType -or $Asset.Name -notmatch '^Plant_v3_[a-f0-9]{64}\.uasset$') {
                throw "Unexpected plant cache entry $($Asset.Name)"
            }
        }
    }
    if ($Package -and !$Assets) { throw 'Bake the requested sites before packaging.' }
    if ($Capture) { $Budget += @('--write', $Cache, [string](4GB)) }
}
if ($Build -or $Materials -or $Capture -or $Package) {
    $Budget += @('--write', $Project, [string](8GB))
}
if (!$Preflight) { $Budget += @('--claim', $Token, '--pid', [string]$PID) }
& $Python -B -X utf8 $Guard @Budget
if ($LASTEXITCODE) { throw 'Storage preflight failed. No build or capture started.' }
if ($Preflight) { return }

try {
New-Item -ItemType Directory $Output | Out-Null
if ($PlantCache) {
    if (!(Test-Path -LiteralPath $Cache)) { New-Item -ItemType Directory $Cache | Out-Null }
    # The /Game/Farm cook rule needs a content path, but generated assets belong to this run.
    $Link = New-Item -ItemType Junction -Path $Mount -Target $Cache
    if ($Capture) {
        $Options += '-FarmBakePlants'
        if ($Options -notcontains '-FarmGrowthAudit') { $Options += '-FarmGrowthAudit' }
    }
}
if ($Window -and (Get-Process -Id $PID).SessionId -eq 0) {
    $Message = 'DXGI presentation requires an interactive desktop. Start TestWindow.cmd in the HZ desktop session.'
    $Message | Out-File -Encoding utf8 "$Output\desktop-required.txt"
    Set-Content "$Output\render.rc" 3
    throw $Message
}

# Incremental UBT also detects a source change following an unsuccessful compile.
if ($Build -or $Materials -or $Capture) {
    $BuildArgs = @('StrawberrySimEditor', 'Win64', 'Development', "-Project=$File",
        '-CompilerVersion=14.50.35737', '-NoHotReloadFromIDE', '-WaitMutex', "-Log=$Output\ubt.txt")
    & "$Engine\Build\BatchFiles\Build.bat" @BuildArgs | Tee-Object "$Output\build.txt"
    Set-Content "$Output\build.rc" $LASTEXITCODE
    if ($LASTEXITCODE) {exit $LASTEXITCODE}
}

# Keep the process handle open to tie ETW, WDDM and exit status to the actual UE PID.
function Invoke-Render([string]$Executable, [string[]]$Flags) {
    if (!$Window) {
        $Flags += '-RenderOffscreen'
        if ($Flags -notcontains '-SharedGpu') { $Flags += '-SharedGpu' }
    }
    $Flags | Out-File -Encoding utf8 "$Output\options.txt"
    # UnrealEditor-Cmd is a console executable. Without a hidden launch the
    # default terminal takes focus on every offscreen capture, even with redirection.
    $Presentation = @{}
    if (!$Window) { $Presentation.WindowStyle = 'Hidden' }
    elseif ($Executable -eq $App) { $Presentation.NoNewWindow = $true } # Keep the interactive UE viewport.
    $Process = Start-Process @Presentation -FilePath $Executable -ArgumentList $Flags -PassThru -WorkingDirectory (Split-Path $Executable) `
        -RedirectStandardOutput "$Output\render-stdout.log" -RedirectStandardError "$Output\render-stderr.log"
    $null = $Process.Handle
    # An offscreen render shares the desktop's adapter. Change only this process's
    # WDDM priority class. It can still fill the GPU when no foreground work is ready.
    if ($Flags -contains '-SharedGpu') {
        try {
            Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;
public static class FarmGpuScheduler {
    [DllImport("gdi32.dll")] public static extern int D3DKMTGetProcessSchedulingPriorityClass(IntPtr h, out int value);
    [DllImport("gdi32.dll")] public static extern int D3DKMTSetProcessSchedulingPriorityClass(IntPtr h, int value);
}
'@
            $before = $after = 0
            # STATUS_INVALID_PARAMETER until the process first opens a WDDM adapter.
            # Give up only the scheduling hint if initialization stalls.
            $wait = [Diagnostics.Stopwatch]::StartNew()
            do {
                $query = [FarmGpuScheduler]::D3DKMTGetProcessSchedulingPriorityClass($Process.Handle, [ref]$before)
            } while ($query -eq -1073741811 -and $wait.Elapsed.TotalSeconds -lt 15 -and !$Process.WaitForExit(100))
            if ($query -ne 0) { throw "WDDM class query failed ($query)" }
            # D3DKMT_SCHEDULINGPRIORITYCLASS_BELOW_NORMAL = 1. Do not promote an idle process.
            $set = [FarmGpuScheduler]::D3DKMTSetProcessSchedulingPriorityClass($Process.Handle, [Math]::Min($before, 1))
            $verify = [FarmGpuScheduler]::D3DKMTGetProcessSchedulingPriorityClass($Process.Handle, [ref]$after)
            "pid=$($Process.Id) before=$before after=$after set=$set query=$verify" |
                Set-Content -LiteralPath "$Output\scheduling.txt"
            if ($set -or $verify -or $after -gt 1) { throw "WDDM scheduling change not verified" }
        } catch {
            Write-Warning "Shared GPU scheduling unavailable: $_"
            $_ | Out-File -Encoding utf8 "$Output\scheduling-error.log"
        }
    }
    if ($Measure) {
        try {
            & "$PSScriptRoot\MeasureGpu.ps1" -TargetPid $Process.Id -Directory $Output -Present:$Window `
                -Desktop:($Flags -contains '-DesktopTrace')
        } catch {
            $_ | Out-File -Encoding utf8 "$Output\measure-error.log"
            Write-Warning $_
        }
    }
    $Process.WaitForExit()
    $Status = $Process.ExitCode
    # A packaged game can exit normally even when the test aborted early.
    $Passed = "$Output\explore-check.txt"
    if (!$Status -and $Flags -contains '-ExploreCheck' -and
        !((Test-Path $Passed) -and (Get-Content -LiteralPath $Passed -Raw).Trim() -eq 'passed') -and
        !((Test-Path "$Output\render.log") -and
          (Select-String -LiteralPath "$Output\render.log" -SimpleMatch 'ExploreCheck passed' -Quiet))) {
        Write-Warning 'ExploreCheck did not reach the end of the interactive tour.'
        $Status = 2
    }
    Set-Content "$Output\render.rc" $Status
    if (Test-Path "$Output\render.log") {Get-Content "$Output\render.log" -Tail 6}
    if ($Status) {exit $Status}
}

function Invoke-Viewer([string]$Stage, [string[]]$Flags) {
    $ArgsList = @($File, '-unattended', '-NoSplash', '-NoSound', '-NoP4', '-dx12',
        '-NoLoadingScreen', '-stdout', '-FullStdOutLogOutput', "-abslog=$Output\$Stage.log",
        '-NoLiveCoding', '-NoMessaging', '-NoTrace', '-DisablePlugins=ModelContextProtocol,UdpMessaging,TcpMessaging')
    if ($Stage -eq 'render') {
        Invoke-Render $App ($ArgsList + $Flags)
        return
    }
    & $App @ArgsList '-RenderOffscreen' @Flags > "$Output\$Stage-stdout.log"
    $Code = $LASTEXITCODE
    Set-Content "$Output\$Stage.rc" $Code
    Get-Content "$Output\$Stage.log" -Tail 6
    if ($Code) {exit $Code}
}
if ($Materials) {
    $Flags = @('-run=pythonscript', '-AllowCommandletRendering', "-script=$Project\Content\Python\farm_material.py")
    if ($Options -contains '-LabMaterials') { $Flags += '-LabMaterials' }
    if ($Options -contains '-SiteMaterials') { $Flags += '-SiteMaterials' }
    if ($Options -contains '-CropMaterials') { $Flags += '-CropMaterials' }
    if ($Options -contains '-StillMaterials') { $Flags += '-StillMaterials' }
    if ($Options -contains '-BerryMaterials') { $Flags += '-BerryMaterials' }
    if ($Options -contains '-AircraftMaterials') { $Flags += '-AircraftMaterials' }
    if ($Options -contains '-FixtureMaterials') { $Flags += '-FixtureMaterials' }
    if ($Options -contains '-ShutterMaterial') { $Flags += '-ShutterMaterial' }
    if ($Options -contains '-RotorMaterials') { $Flags += '-RotorMaterials' }
    Invoke-Viewer 'materials' $Flags
}
if ($Capture -or $Game) {
    $Data = "$Runs\data"
    $Samples = 'F:\UE\Task8\samples'
    if ($Game -and ($Options -contains '-Sample')) {
        $Data = "$Runs\dist\$Game\Windows\data"
        $Samples = "$Runs\dist\$Game\Windows\samples"
        if (!(Test-Path "$Data\fuyang\sample\scene.json")) { throw 'Missing packaged sample data' }
    }
    $Render = @('-windowed', "-FarmOutput=$Output")
    # Exercise the same package-relative paths as a double click, without any shared fallback.
    if (!($Game -and ($Options -contains '-Explore'))) {
        if (!($Options -match '^-FarmData=')) { $Render += "-FarmData=$Data" }
        if (!($Options -match '^-Samples=')) { $Render += "-Samples=$Samples" }
    }
    # UE takes the first matching option. Do not mask explicit 4K capture dimensions.
    if (!($Options -match '^-ResX=')) { $Render += '-ResX=1920' }
    if (!($Options -match '^-ResY=')) { $Render += '-ResY=1080' }
    $Render += $Options
    if ($Game) {
        $Exe = "$Runs\dist\$Game\Windows\StrawberrySim\Binaries\Win64\StrawberrySim.exe"
        if (!(Test-Path -LiteralPath $Exe)) {
            $Exe = Join-Path (Split-Path $Exe) 'StrawberrySim-Win64-Shipping.exe'
        }
        $Render += @('-dx12', '-unattended', '-NoSound', '-NoSplash', '-NoMessaging',
            '-NoTrace', '-DisablePlugins=ModelContextProtocol,UdpMessaging,TcpMessaging', "-abslog=$Output\render.log")
        Invoke-Render $Exe $Render
    } else {
        Invoke-Viewer 'render' (@('-game') + $Render)
        if ($PlantCache) {
            $Meshes = Import-Csv -LiteralPath "$Output\plant-meshes.csv"
            if ([int]$Meshes.nanite -lt 1 -or $Meshes.nanite -ne $Meshes.eligible) {
                throw 'Incomplete Nanite plant bake'
            }
        }
    }
}
if ($Package) {
    if (($Options -contains '-Sites') -and
        ($Package -ne 'Win64' -or $Options -notcontains '-Sample' -or $Options -notcontains '-Explore')) {
        throw 'Use -Sites with Win64 -Sample -Explore'
    }
    $Destination = Join-Path "$Runs\dist" $Name
    if (Test-Path $Destination) {throw 'Archive already exists'}
    if ($LinuxShipping -and $Package -ne 'Linux') { throw 'LinuxShipping requires -Package Linux' }
    if ($WinShipping -and $Package -ne 'Win64') { throw 'WinShipping requires -Package Win64' }
    # UE 5.9 Development listens for remote trace commands even with -NoTrace.
    # Keep the desktop viewer local by default. Leave capture-only builds alone.
    $LocalViewer = $Package -eq 'Win64' -and $Options -contains '-Explore' -and !$WinDevelopment
    $Config = if ($LinuxShipping -or $WinShipping -or $LocalViewer) { 'Shipping' } else { 'Development' }
    # UE 5.9 omits its platform subdirectory if ANY path component starts with
    # the platform name (e.g. linux02). Request the final directory explicitly.
    $Platform = if ($Package -eq 'Linux') { 'Linux' } else { 'Windows' }
    $Cook = @('BuildCookRun', "-project=$File", '-nop4', "-platform=$Package", "-clientconfig=$Config",
        '-map=/Engine/Maps/Entry', '-build', '-cook', '-pak', '-stage', '-archive', "-archivedirectory=$Destination\$Platform",
        '-nodebuginfo', '-unattended', '-utf8output')
    if ($Package -eq 'Win64') { $Cook += '-ubtargs=-CompilerVersion=14.50.35737' }
    & "$Engine\Build\BatchFiles\RunUAT.bat" @Cook > "$Output\package.log"
    $Code = $LASTEXITCODE
    Set-Content "$Output\cook.rc" $Code
    # A successful cook is only the first step. Keep a failure indicator
    # until the data, launchers and transfer archive are all complete.
    Set-Content "$Output\package.rc" $(if ($Code) { $Code } else { 1 })
    Get-Content "$Output\package.log" -Tail 10
    if ($Code) {exit $Code}
    if ($Package -eq 'Win64') {
        $Root = "$Destination\Windows"
        # A desktop re-test must use the checkout and archive that built the package.
        $WindowScript = (Get-Content "$Project\Source\TestWindow.cmd" -Raw).Replace('@ARCHIVE@', $Name)
        $WindowScript = $WindowScript.Replace('@RUNNER@', $PSCommandPath).Replace('@RUNS@', $Runs)
        if ($Options -contains '-Sample') {
            # The short bay is a self-contained archive. Never include another hall or a full flight.
            $Source = Join-Path $PackageData 'fuyang'
            $Farm = "$Root\data\fuyang"
            New-Item -ItemType Directory -Path "$Farm\sample","$Root\samples" -Force | Out-Null
            Get-ChildItem -Path $Source -File | Where-Object {
                $_.Name -match '^((aircraft|hall|slab)(\.jpg|-(fine|relief)\.png)|berries-(fine|relief)\.png|bracket\.png|(plate|tag|tape)-\d+\.png)$'
            } | Copy-Item -Destination $Farm
            foreach ($FileName in 'scene.json','geometry.bin','bounce.json') {
                Copy-Item "$Source\sample\$FileName" "$Farm\sample"
            }
            foreach ($FileName in 'demo.jsonl','demo.bin') { Copy-Item "F:\UE\Task8\samples\$FileName" "$Root\samples" }
            Copy-Item "$Project\Source\Sample.cmd" "$Root\Show.cmd"
            Copy-Item "$Project\Source\PlaySample.cmd" $Root
            if ($Options -contains '-Explore') {
                foreach ($Model in '03','04') {
                    $Target = "$Farm\aircraft\$Model"
                    New-Item -ItemType Directory -Path $Target -Force | Out-Null
                    foreach ($FileName in 'scene.json','geometry.bin') {
                        Copy-Item "$Source\aircraft\$Model\$FileName" $Target
                    }
                }
                if ($Options -contains '-Sites') {
                    & 'F:\UE\Workspace\Env9\Scripts\python.exe' -B "$PSScriptRoot\site_data.py" $PackageData $Root
                    if ($LASTEXITCODE) { throw 'Failed to verify and stage site data' }
                    Copy-Item "$Project\Source\Fuyang.cmd" $Root
                    Copy-Item "$Project\Source\ExploreFast.cmd" $Root
                }
                Copy-Item "$Project\Source\Explore.cmd" $Root
                Copy-Item "$Project\Source\ExploreSlideshow.cmd" $Root
                Copy-Item "$Project\Source\ExploreRaster.cmd" $Root
                Copy-Item "$Project\Source\Lab.cmd" $Root
                if ($PlantCache) {
                    Copy-Item "$Project\Source\ExploreNanite.cmd" $Root
                    Copy-Item "$Project\Source\ExploreHardwareNanite.cmd" $Root
                    Copy-Item "$Project\Source\ExploreFastRT.cmd" $Root
                }
                Copy-Item "$Project\Source\ExploreHardware.cmd" $Root
                Copy-Item "$Project\Content\Explore\OFL.txt" "$Root\Explore-Fonts.txt"
            }
            $WindowScript = $WindowScript.Replace("'-Detail'", "'-Sample'").Replace("'-View=follow'", "'-View=stroll'")
        } else {
            $Show = Get-Content "$Project\Source\Show.cmd" -Raw
            $Show.Replace('@RUNS@', $Runs) | Set-Content -Encoding ascii "$Root\Show.cmd"
        }
        $WindowScript | Set-Content -Encoding ascii "$Root\TestWindow.cmd"
        if ($Config -eq 'Shipping') {
            $Twin = (Get-Content "$Project\Source\Twin.cmd" -Raw).Replace('@ARCHIVE@', $Name)
            $Twin.Replace('@SOURCE@', $PSScriptRoot).Replace('@RUNS@', $Runs) |
                Set-Content -Encoding ascii "$Root\Twin.cmd"
        }
    }
    if ($Config -eq 'Shipping') {
        # The station must identify the one-way protocol before launching a local package.
        $Suffix = if ($Package -eq 'Linux') { '' } else { '.exe' }
        $Bin = "$Destination\$Platform\StrawberrySim\Binaries\$Package"
        $Program = "$Bin\StrawberrySim-$Package-Shipping$Suffix"
        $Version = Get-Content "$Engine\Build\Build.version" -Raw | ConvertFrom-Json
        @{
            protocol = 1
            build = $Name
            engine = "$($Version.MajorVersion).$($Version.MinorVersion).$($Version.PatchVersion)"
            changelist = $Version.Changelist
            sha256 = (Get-FileHash -LiteralPath $Program -Algorithm SHA256).Hash.ToLower()
        } | ConvertTo-Json | Set-Content -Encoding ascii "$Bin\digital-twin.json"
    }
    # Transfer only the staged game. Each architecture uses its native product.
    if ($Package -eq 'Linux') {
        & 'F:\UE\Workspace\Env9\Scripts\python.exe' -B "$PSScriptRoot\linux_tar.py" $Destination "$Output\Linux.tar"
    } else {
        tar -cf "$Output\$Package.tar" -C $Destination .
    }
    if ($LASTEXITCODE) {exit $LASTEXITCODE}
    Set-Content "$Output\package.rc" 0
}
exit 0
} finally {
    if ($PlantCache -and $Link) {
        $Current = Get-Item -LiteralPath $Mount -Force -ErrorAction SilentlyContinue
        if ($Current.LinkType -eq 'Junction' -and [string]$Current.Target -eq $Cache) {
            [IO.Directory]::Delete($Mount, $false)
        } else { Write-Warning "PlantCache mount changed. Check $Mount" }
    }
    & $Python -B -X utf8 $Guard --release $Token
    if ($LASTEXITCODE) { Write-Warning "Cannot release storage reservation $Token" }
}
