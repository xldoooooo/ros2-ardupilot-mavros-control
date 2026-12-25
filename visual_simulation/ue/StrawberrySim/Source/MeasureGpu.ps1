# Sample WDDM counters for one UE process. Keep raw QPC and 100 ns deltas
# so the offline report can exclude startup without guessing a warmup time.
param(
    [Parameter(Mandatory)][int]$TargetPid,
    [Parameter(Mandatory)][string]$Directory,
    [switch]$Present,
    [switch]$Desktop,
    [ValidateRange(100, 5000)][int]$IntervalMs = 250,
    [string]$PresentMon = "$env:ProgramFiles\AMD\CNext\CNext\PresentMon-x64.exe"
)
$ErrorActionPreference = 'Stop'

# Only compare matching counters. Summing parallel engines can exceed 100%.
function Get-FarmGpuInterval($Before, $After, $ProcessMemory, $AdapterMemory) {
    $Total = @{}
    $Prefix = "pid_$($TargetPid)_"
    foreach ($Value in $After.Values) {
        $Name = $Value.InstanceName
        $Old = $Before[$Name]
        if (!$Old -or $Old.RawValue -gt $Value.RawValue) {continue}
        $Start = $Name.IndexOf('luid_')
        if ($Start -lt 0) {continue}
        $Key = $Name.Substring($Start)
        $Total[$Key] += $Value.RawValue - $Old.RawValue
    }
    foreach ($Value in $After.Values) {
        $Name = $Value.InstanceName
        if (!$Name.StartsWith($Prefix)) {continue}
        $Key = $Name.Substring($Prefix.Length)
        if ($Key -notmatch '^(luid_\w+_phys_\d+)_eng_(\d+)_engtype_(.+)$') {continue}
        $Card = $Matches[1]
        $Old = $Before[$Name]
        if (!$Old -or $Old.RawValue -gt $Value.RawValue) {continue}
        $Sample = $Value.Sample
        if ($Sample.CounterType -ne [Diagnostics.PerformanceCounterType]::Timer100Ns) {
            throw "Unexpected GPU timer: $($Sample.CounterType)"
        }
        [PSCustomObject]@{
            start_qpc = $Old.Sample.TimeStamp
            end_qpc = $Sample.TimeStamp
            elapsed_100ns = $Sample.TimeStamp100nSec - $Old.Sample.TimeStamp100nSec
            adapter = $Card
            engine = $Matches[2]
            kind = $Matches[3]
            ue_100ns = $Value.RawValue - $Old.RawValue
            total_100ns = $Total[$Key]
            ue_dedicated = $ProcessMemory['Dedicated Usage'][$Prefix + $Card].RawValue
            ue_local = $ProcessMemory['Local Usage'][$Prefix + $Card].RawValue
            dedicated = $AdapterMemory['Dedicated Usage'][$Card].RawValue
            shared = $AdapterMemory['Shared Usage'][$Card].RawValue
        }
    }
}

$Target = Get-Process -Id $TargetPid
if ($Target.ProcessName -notmatch '^(StrawberrySim|UnrealEditor)(-.*)?$') {throw 'Expected the UE executable PID'}
$Directory = (Resolve-Path -LiteralPath $Directory).Path
$Meta = [ordered]@{
    pid = $TargetPid
    executable = $Target.ProcessName
    session = $Target.SessionId
    qpc_hz = [Diagnostics.Stopwatch]::Frequency
    period_ms = $IntervalMs
    adapters = @{}
    present_requested = [bool]$Present
}
$DesktopTrace = $null
if ($Desktop) {
    # Track the compositor's present timings only, without any keyboard/mouse events.
    try {
        $Compositor = @(Get-Process -Name dwm | Where-Object { $_.SessionId -gt 0 })
        if ($Compositor.Count -ne 1) { throw 'Expected a single interactive desktop' }
        $DesktopSession = "FarmDesktop_$([Guid]::NewGuid().ToString('N'))"
        $Flags = @('--process_id', $Compositor[0].Id, '--session_name', $DesktopSession,
                   '--no_console_stats', '--no_track_input', '--v1_metrics', '--qpc_time',
                   '--output_file', ('"{0}\desktop.csv"' -f $Directory))
        $Logs = @{
            RedirectStandardOutput = "$Directory\desktop.log"
            RedirectStandardError = "$Directory\desktop-error.log"
        }
        $DesktopTrace = Start-Process -FilePath $PresentMon -ArgumentList $Flags -WindowStyle Hidden -PassThru @Logs
        $null = $DesktopTrace.Handle
        $Meta.desktop_flags = $Flags
    } catch {
        $Meta.desktop_error = $_.Exception.Message
        Write-Warning $Meta.desktop_error
    }
}
$Trace = $null
if ($Present) {
    # Never take over an existing ETW session. Ignore input events and keep dropped frames.
    $Session = "Farm_$([Guid]::NewGuid().ToString('N'))"
    $Flags = @('--process_id', $TargetPid, '--session_name', $Session, '--no_console_stats',
               '--no_track_input', '--v1_metrics', '--qpc_time', '--terminate_on_proc_exit',
               '--output_file', ('"{0}\present.csv"' -f $Directory))
    try {
        $Logs = @{
            RedirectStandardOutput = "$Directory\present.log"
            RedirectStandardError = "$Directory\present-error.log"
        }
        $Trace = Start-Process -FilePath $PresentMon -ArgumentList $Flags -WindowStyle Hidden -PassThru @Logs
        $null = $Trace.Handle  # Keep access to the exit code after the target terminates.
        $Meta.present_mon = $PresentMon
        $Meta.present_flags = $Flags
    } catch {
        $Meta.present_error = $_.Exception.Message
        Write-Warning $Meta.present_error
    }
}

try {
    # The registry retains obsolete LUIDs. Use names only for keys present in the counters.
    $Names = @{}
    foreach ($Key in Get-ChildItem -LiteralPath 'HKLM:\SOFTWARE\Microsoft\DirectX' -ErrorAction SilentlyContinue) {
        $Info = Get-ItemProperty -LiteralPath $Key.PSPath -ErrorAction SilentlyContinue
        if ($Info.AdapterLuid) {
            $Id = 'luid_0x{0:X8}_0x{1:X8}' -f ($Info.AdapterLuid -shr 32), ($Info.AdapterLuid -band 0xFFFFFFFFL)
            $Names[$Id] = $Info.Description
        }
    }
    $Engines = [Diagnostics.PerformanceCounterCategory]::new('GPU Engine')
    $ProcessMem = [Diagnostics.PerformanceCounterCategory]::new('GPU Process Memory')
    $AdapterMem = [Diagnostics.PerformanceCounterCategory]::new('GPU Adapter Memory')
    $Rows = [Collections.Generic.List[object]]::new()
    $Before = $Engines.ReadCategory()['Utilization Percentage']
    while (!$Target.WaitForExit($IntervalMs)) {
        $After = $Engines.ReadCategory()['Utilization Percentage']
        $ProcessMemory = $ProcessMem.ReadCategory()
        $AdapterMemory = $AdapterMem.ReadCategory()
        foreach ($Row in Get-FarmGpuInterval $Before $After $ProcessMemory $AdapterMemory) {
            $Meta.adapters[$Row.adapter] = $Names[($Row.adapter -replace '_phys_\d+$', '')]
            $Rows.Add($Row)
        }
        $Before = $After
    }
    if (!$Rows.Count) {throw 'No GPU Engine counter pairs for the UE process'}
    $Rows | Export-Csv -LiteralPath "$Directory\gpu.csv" -NoTypeInformation -Encoding UTF8
} catch {
    $Meta.counter_error = $_.Exception.Message
    Write-Warning $Meta.counter_error
    $Target.WaitForExit()
} finally {
    if ($DesktopTrace) {
        if (!$DesktopTrace.HasExited) {
            & $PresentMon --session_name $DesktopSession --terminate_existing_session
            $DesktopTrace.WaitForExit()
        }
        $Meta.desktop_rc = $DesktopTrace.ExitCode
        if ($DesktopTrace.ExitCode -or !(Test-Path -LiteralPath "$Directory\desktop.csv")) {
            Write-Warning "No valid compositor trace. See $Directory\desktop-error.log"
        }
    }
    if ($Trace) {
        if (!$Trace.WaitForExit(5000)) {
            # A process may exit before PresentMon observes its first presentation.
            & $PresentMon --session_name $Session --terminate_existing_session
            $Trace.WaitForExit()
        }
        $Meta.present_rc = $Trace.ExitCode
        if ($Trace.ExitCode -or !(Test-Path -LiteralPath "$Directory\present.csv")) {
            Write-Warning "No valid PresentMon trace. See $Directory\present-error.log"
        }
    }
    $Meta | ConvertTo-Json -Depth 4 | Set-Content -LiteralPath "$Directory\gpu.json" -Encoding UTF8
}
