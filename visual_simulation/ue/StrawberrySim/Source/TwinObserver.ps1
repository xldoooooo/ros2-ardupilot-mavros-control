# Open only a locally installed HZ Shipping game. No station command or path
# comes from the network. The first display header selects preinstalled data.
param(
    [Parameter(Mandatory)][string]$Runs,
    [Parameter(Mandatory)][ValidatePattern('^[A-Za-z0-9_-]+$')][string]$Game,
    [switch]$OffscreenCheck
)
$ErrorActionPreference = 'Stop'
$Runs = (Resolve-Path -LiteralPath $Runs).Path
$Bin = "$Runs\dist\$Game\Windows\StrawberrySim\Binaries\Win64"
$Stamp = Get-Content -Raw -LiteralPath "$Bin\digital-twin.json" | ConvertFrom-Json
$Hash = (Get-FileHash -LiteralPath "$Bin\StrawberrySim-Win64-Shipping.exe").Hash
if ($Stamp.protocol -ne 1 -or $Stamp.build -ne $Game -or $Hash -ne $Stamp.sha256) {
    throw 'Digital twin package mismatch. Check the Shipping build.'
}

# Read a single standard little-endian display header. Never send a reply.
function Read-DisplayHeader {
    $Client = [Net.Sockets.TcpClient]::new()
    try {
        $Client.ReceiveTimeout = 8000
        $Client.Connect('127.0.0.1', 18785)
        $Reader = [IO.BinaryReader]::new($Client.GetStream())
        $Length = $Reader.ReadUInt32()
        if (!$Length -or $Length -gt 65536) { throw 'Invalid observer header length' }
        $Bytes = $Reader.ReadBytes($Length)
        if ($Bytes.Length -ne $Length) { throw 'Observer disconnected before sending a complete header' }
        return [Text.Encoding]::UTF8.GetString($Bytes) | ConvertFrom-Json
    } finally {
        $Client.Dispose()
    }
}

Write-Host 'Enable the HZ observer in RotorStack first. Reading the one-way display stream...'
$Header = Read-DisplayHeader
$Site = [string]$Header.scene
$Model = [string]$Header.twin.airframe
$Layout = [string]$Header.layout_hash
if ($Header.twin.v -ne 1 -or $Header.sensor -or $Header.captures -or
    $Site -cnotin @('fuyang','jiande') -or $Model -cnotin @('01','03','04') -or
    ($Layout -cne "legacy-$Site-v1" -and $Layout -cnotmatch '^[a-f0-9]{64}$')) {
    throw 'An incompatible sender owns port 18785. No viewer was started.'
}
$Folders = @("$Runs\data") + @(Get-ChildItem -Directory -LiteralPath "$Runs\data" |
    ForEach-Object { $_.FullName })
$Body = $Data = $null
foreach ($Folder in $Folders) {
    $Aircraft = "$Folder\fuyang"
    if ($Model -ne '01') { $Aircraft += "\aircraft\$Model" }
    if (!$Body -and (Test-Path -LiteralPath "$Aircraft\scene.json") -and
        (Test-Path -LiteralPath "$Aircraft\geometry.bin") -and
        (Test-Path -LiteralPath "$Folder\fuyang\aircraft-fine.png") -and
        (Test-Path -LiteralPath "$Folder\fuyang\aircraft-relief.png")) {
        $Mesh = Get-Content -Raw -Encoding utf8 -LiteralPath "$Aircraft\scene.json" | ConvertFrom-Json
        if (($Model -eq '01' -and $Mesh.farm -ceq 'fuyang' -or $Mesh.model -ceq $Model) -and
            $Mesh.geometry_sha256 -and $Mesh.geometry_sha256 -eq (Get-FileHash "$Aircraft\geometry.bin").Hash) {
            $Body = $Folder
        }
    }
    $Path = "$Folder\$Site\scene.json"
    if ($Data -or !(Test-Path -LiteralPath $Path)) { continue }
    $Scene = Get-Content -Raw -Encoding utf8 -LiteralPath $Path | ConvertFrom-Json
    if ($Scene.farm -cne $Site) { continue }
    if ($Layout -ceq "legacy-$Site-v1") {
        if ($Scene.legacy_hall_hash -and $Scene.legacy_hall_hash -ceq $Header.hall_hash) { $Data = $Folder }
    } elseif ($Scene.layout_hash -ceq $Layout -and $Scene.revision -eq $Header.layout_revision -and
              $Scene.organ_hash -and $Scene.organ_hash -ceq $Header.organ_hash) {
        $Data = $Folder
    }
}
$Flags = @('-DigitalTwin','-TwinRemote','-StatePort=18785',"-Farm=$Site","-Airframe=$Model",
           '-ForceRes','-NoScreenMessages','-NoCrashDialog')
if (!$Body) { throw "Missing verified aircraft data for $Model under $Runs\data" }
if ($Header.twin.sketch -eq $true -and $Layout -cmatch '^[a-f0-9]{64}$') {
    $Data = $Body
    $Flags += "-TwinSketch=$Layout"
} else {
    if (!$Data) { throw "No matching $Site layout $Layout under $Runs\data" }
    $Flags += @('-Mega','-LightDownsample=1')
}
$Name = 'twin-' + [guid]::NewGuid().ToString('N')
$Flags += @("-FarmData=$Data","-TwinBodyData=$Body","-UserDir=$Runs\$Name\user")
if ($OffscreenCheck) { $Flags += @('-TwinCheck','-TwinNoShots') }
Write-Host "Read-only $Site / $Model / $Layout. Output $Runs\$Name"
& "$PSScriptRoot\run.ps1" -Runs $Runs -Name $Name -Game $Game -Window:(!$OffscreenCheck) -Options $Flags
exit $LASTEXITCODE
