# Generate UE geometry and lighting on native Windows. Physics and SITL stay on Ubuntu.
param(
    [Parameter(Mandatory)][string]$Output,
    [ValidateSet('sample', 'fuyang', 'jiande')][string]$Site = 'sample',
    [string]$Python = 'F:\UE\Workspace\Env9\Scripts\python.exe'
)
$ErrorActionPreference = 'Stop'
$Root = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Output)
$Python = (Get-Command $Python -CommandType Application -ErrorAction Stop | Select-Object -First 1).Source

# Resolve caller-relative paths before changing to the repository root.
Push-Location "$PSScriptRoot\..\.."
try {
    $Sample = $Site -eq 'sample'
    $Farm = if ($Sample) { 'fuyang' } else { $Site.ToLowerInvariant() }
    $Scope = if ($Sample) { '--sample' } else { '--detail' }
    $Layer = if ($Sample) { 'sample' } else { 'detail' }
    $Folder = Join-Path $Root $Farm
    & $Python -m visual_simulation.ue.export --farm $Farm $Scope --output $Root
    if ($LASTEXITCODE) { throw "Geometry export failed ($LASTEXITCODE)" }

    # Match the direct-light falloff used by prepare.sh and FarmProfile.cpp.
    & $Python -m visual_simulation.ue.bounce --folder "$Folder\$Layer" --canopy --throw 4.2 --inner-throw 2.4
    if ($LASTEXITCODE) { throw "Lighting bake failed ($LASTEXITCODE)" }
    if (!$Sample) {
        $Summary = & $Python -m visual_simulation.ue.bake --folder $Folder --output "$Folder\static.bin"
        if ($LASTEXITCODE) { throw "Static bake failed ($LASTEXITCODE)" }
        $Summary | Set-Content -Encoding ascii "$Folder\bake.json"
    }
} finally {
    Pop-Location
}
