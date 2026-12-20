param([string]$Build)
$ErrorActionPreference = 'Stop'
$Build = (Resolve-Path -LiteralPath $Build).Path
$root = Join-Path $Build ("package-test-" + [guid]::NewGuid())
$game = Join-Path $root 'Steam Library\Euro Truck Simulator 2'
$bin = Join-Path $game 'bin\win_x64'
$plugins = Join-Path $bin 'plugins'
New-Item -Path $root -ItemType Directory | Out-Null
New-Item -Path $bin -ItemType Directory | Out-Null
New-Item -Path "$bin\eurotrucks2.exe" -ItemType File | Out-Null

& "$PSScriptRoot\..\packaging\build.ps1" -Build $Build -Output $root
$zip = Get-ChildItem -LiteralPath $root -Filter 'DockPilot-*-preview-x64.zip'
if (!$zip) { throw 'Missing development preview ZIP' }
$package = Join-Path $root 'offline'
Expand-Archive -LiteralPath $zip.FullName -DestinationPath $package
$expected = 'setup.ps1','dockpilot.dll','dockpilot-core.exe','dockpilot-diag.exe','dockpilot-replay.exe',
    'opencv_world4120.dll','dockpilot-preview.json','calibration\catalog.txt','vc_redist.x64.exe',
    'LICENSE','OpenCV-LICENSE','sdk_license.txt','docs\install.md','docs\report.md','tools\report.ps1'
$contents = Get-ChildItem -LiteralPath $package -File -Recurse -Force |
    ForEach-Object { $_.FullName.Substring($package.Length + 1) }
$diff = Compare-Object $expected $contents
if ($diff) { throw "Unexpected or missing package files: $($diff.InputObject)" }
$setup = Join-Path $package 'setup.ps1'

function Invoke-TestSetup([string]$Action, [switch]$Running) {
    if ((Split-Path (Resolve-Path -LiteralPath $root).Path -Parent) -ne $Build -or
        (Resolve-Path -LiteralPath $game).Path -ne "$root\Steam Library\Euro Truck Simulator 2") {
        throw 'Expected the temporary game directory'
    }
    $exe = Get-Item -LiteralPath "$game\bin\win_x64\eurotrucks2.exe"
    foreach ($path in $root,"$root\Steam Library",$game,"$game\bin",$bin,$exe.FullName) {
        if ((Get-Item -LiteralPath $path).Attributes -band [IO.FileAttributes]::ReparsePoint) {
            throw "Redirected test path: $path"
        }
    }
    if ($exe.PSIsContainer -or $exe.Length -ne 0) {
        throw 'Expected the empty test executable in the temporary installation'
    }
    # Only the packaged setup invoked below sees this simulated process.
    function Get-Process {
        [CmdletBinding()]
        param([string]$Name)
        if ($Name -ne 'eurotrucks2') { throw "Unexpected process query: $Name" }
        if ($Running) { [pscustomobject]@{ ProcessName = $Name; Path = $exe.FullName } }
    }
    & $setup -Game $game -Action $Action
}

function Get-GameState {
    Get-ChildItem -LiteralPath $game -Recurse -Force | ForEach-Object {
        $hash = if (!$_.PSIsContainer) { (Get-FileHash -LiteralPath $_.FullName).Hash }
        "$($_.FullName) $hash"
    }
}

function Confirm-RunningRefusal([string]$Action) {
    $before = Get-GameState
    try {
        Invoke-TestSetup $Action -Running
        throw "$Action allowed while ETS2 was running"
    } catch {
        if ($_.Exception.Message -cne 'Exit ETS2 before setup') { throw }
    }
    if (Compare-Object $before (Get-GameState) -CaseSensitive) {
        throw "Blocked $Action changed the game directory"
    }
}

Confirm-RunningRefusal Install
Invoke-TestSetup Install
Confirm-RunningRefusal Uninstall
foreach ($name in 'dockpilot.dll','dockpilot-core.exe','opencv_world4120.dll') {
    $installed = Get-FileHash -LiteralPath "$plugins\$name"
    if ($installed.Hash -ne (Get-FileHash -LiteralPath "$Build\Release\$name").Hash) {
        throw "Installed an unexpected $name"
    }
}
if ((Get-Content -LiteralPath "$plugins\calibration\catalog.txt" -Raw).Trim() -cne 'DP1') {
    throw 'Preview must not include unverified combinations'
}
$originalAppData = $env:LOCALAPPDATA
Push-Location -LiteralPath $plugins
try {
    $folder = & "$Build\Release\host.exe" probe
    if ($LASTEXITCODE) { throw 'Installed components failed the rejected attempt' }
    $env:LOCALAPPDATA = Join-Path $plugins $folder
    $logs = "$env:LOCALAPPDATA\DockPilot\logs"
    $run = Get-ChildItem -LiteralPath $logs -Directory
    $events = & "$package\dockpilot-diag.exe" export $run.Name | ConvertFrom-Json
    if ($LASTEXITCODE -or !($events | Where-Object event -eq 'attempt.rejected')) {
        throw 'Missing diagnostic evidence'
    }
} finally {
    $env:LOCALAPPDATA = $originalAppData
    Pop-Location
}

# Earlier previews may have had a different core binary.
Set-Content -LiteralPath "$plugins\another-mod.dll" -Value 'keep'
Set-Content -LiteralPath "$plugins\dockpilot-core.exe" -Value 'previous'
$receipt = "$plugins\dockpilot-preview.json"
$previous = Get-Content -LiteralPath $receipt -Raw | ConvertFrom-Json
$previous.'dockpilot-core.exe' = (Get-FileHash -LiteralPath "$plugins\dockpilot-core.exe").Hash
$previous | ConvertTo-Json | Set-Content -LiteralPath $receipt
Invoke-TestSetup Install
if ((Get-FileHash -LiteralPath "$plugins\dockpilot-core.exe").Hash -ne
    (Get-FileHash -LiteralPath "$Build\Release\dockpilot-core.exe").Hash) {
    throw 'Upgrade did not replace the older core'
}
Invoke-TestSetup Uninstall
foreach ($file in 'dockpilot.dll','dockpilot-core.exe','opencv_world4120.dll','calibration\catalog.txt','dockpilot-preview.json') {
    if (Test-Path -LiteralPath "$plugins\$file") { throw "Uninstall left $file" }
}
if ((Get-Content -LiteralPath "$plugins\another-mod.dll") -ne 'keep' -or
    !(Test-Path -LiteralPath $logs)) { throw 'Removed unrelated data' }

function Confirm-Refusal([string]$Reason) {
    try { Invoke-TestSetup Install }
    catch { return }
    throw "Unsafe installation accepted: $Reason"
}

$catalog = "$package\calibration\catalog.txt"
$source = Get-Item -LiteralPath $catalog
$attributes = $source.Attributes
$source.Attributes = $attributes -bor [IO.FileAttributes]::ReadOnly
Set-Content -LiteralPath "$plugins\dockpilot.dll" -Value 'not ours'
Confirm-Refusal 'unmanaged file'
if ((Get-Content -LiteralPath "$plugins\dockpilot.dll") -ne 'not ours' -or
    (Test-Path -LiteralPath "$plugins\calibration\catalog.txt") -or
    (Test-Path -LiteralPath "$plugins\opencv_world4120.dll") -or
    (Test-Path -LiteralPath "$plugins\dockpilot-core.exe") -or
    (Test-Path -LiteralPath $receipt)) { throw 'File conflict left a partial install' }
Remove-Item -LiteralPath "$plugins\dockpilot.dll"
Invoke-TestSetup Install
Invoke-TestSetup Uninstall
if ((Get-ChildItem -LiteralPath $bin -Filter 'dockpilot-backup-*') -or
    (Test-Path -LiteralPath "$plugins\calibration\catalog.txt")) { throw 'Uninstall left a read-only payload' }
$source.Attributes = $attributes

$manifest = "$package\dockpilot-preview.json"
$original = Get-Content -Raw -LiteralPath $manifest
Set-Content -LiteralPath $catalog -Encoding Ascii -Value "DP1 99"
Confirm-Refusal 'damaged package'
$changed = $original | ConvertFrom-Json
$changed.'calibration\catalog.txt' = (Get-FileHash -LiteralPath $catalog).Hash
$changed | ConvertTo-Json | Set-Content -LiteralPath $manifest -Encoding UTF8
Confirm-Refusal 'unapproved calibration'
Copy-Item -LiteralPath "$PSScriptRoot\..\calibration\catalog.txt" -Destination $catalog
Set-Content -LiteralPath $manifest -Value $original -Encoding UTF8

$redirect = Join-Path $root 'redirect'
New-Item -Path $redirect -ItemType Directory | Out-Null
[IO.Directory]::Delete("$plugins\calibration")
New-Item -Path "$plugins\calibration" -ItemType Junction -Target $redirect | Out-Null
Confirm-Refusal 'redirected calibration directory'
if (Get-ChildItem -LiteralPath $redirect) { throw 'Wrote outside the plugin directory' }
[IO.Directory]::Delete("$plugins\calibration")
if ((Split-Path (Resolve-Path -LiteralPath $root).Path -Parent) -eq $Build -and
    !(Get-ChildItem -LiteralPath $root -Recurse -Attributes ReparsePoint)) {
    Remove-Item -LiteralPath $root -Recurse -Force
}
