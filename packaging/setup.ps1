param(
    [Parameter(Mandatory)][string]$Game,
    [ValidateSet('Install','Uninstall')][string]$Action = 'Install'
)
$ErrorActionPreference = 'Stop'
$Game = (Resolve-Path -LiteralPath $Game).Path
$bin = Join-Path $Game 'bin\win_x64'
if (!(Test-Path -LiteralPath "$bin\eurotrucks2.exe" -PathType Leaf)) {
    throw 'Choose the Euro Truck Simulator 2 installation directory'
}
if (Get-Process -Name eurotrucks2 -ErrorAction Ignore) { throw 'Exit ETS2 before setup' }
$plugins = Join-Path $bin 'plugins'
$receipt = 'dockpilot-preview.json'
$files = 'calibration\catalog.txt','opencv_world4120.dll','dockpilot-core.exe','dockpilot.dll'

function Confirm-Payload([string]$Directory) {
    $hashes = Get-Content -LiteralPath "$Directory\$receipt" -Raw -Encoding UTF8 | ConvertFrom-Json
    foreach ($file in $files) {
        $hash = (Get-FileHash -LiteralPath "$Directory\$file").Hash
        if (!$hash -or $hash -ne $hashes.$file) { throw "Unexpected contents of $file in $Directory" }
    }
}

foreach ($path in "$Game\bin",$bin,$plugins,"$plugins\calibration") {
    if ((Get-Item -LiteralPath $path -Force -ErrorAction Ignore).Attributes -band [IO.FileAttributes]::ReparsePoint) {
        throw "Refusing redirected directory $path"
    }
}
$installed = Test-Path -LiteralPath "$plugins\$receipt"
if ($installed) { Confirm-Payload $plugins }
if ($Action -eq 'Install') {
    Confirm-Payload $PSScriptRoot
    if ((Get-Content -LiteralPath "$PSScriptRoot\calibration\catalog.txt" -Raw).Trim() -cne 'DP1') {
        throw 'Unapproved calibration in development preview'
    }
    if (!$installed) {
        foreach ($file in $files) {
            if (Test-Path -LiteralPath "$plugins\$file") { throw "Unmanaged plugin file: $file" }
        }
    }
    New-Item -Path "$plugins\calibration" -ItemType Directory -Force | Out-Null
} elseif (!$installed) { return }

$backup = Join-Path $bin ("dockpilot-backup-" + [guid]::NewGuid())
$stored = @()
$copied = @()
try {
    if ($installed) {
        New-Item -Path $backup -ItemType Directory | Out-Null
        foreach ($file in $files + $receipt) {
            Move-Item -LiteralPath "$plugins\$file" -Destination $backup
            $stored += $file
        }
    }
    if ($Action -eq 'Install') {
        foreach ($file in $files + $receipt) {
            [IO.File]::Copy("$PSScriptRoot\$file", "$plugins\$file")
            $copied += $file
        }
        Confirm-Payload $plugins
    }
} catch {
    # Copy preserves read-only attributes. Only undo copies completed by this install.
    foreach ($file in $copied) { Remove-Item -LiteralPath "$plugins\$file" -Force }
    foreach ($file in $stored) {
        Move-Item -LiteralPath "$backup\$(Split-Path $file -Leaf)" -Destination "$plugins\$file"
    }
    throw
}
foreach ($file in $stored) { Remove-Item -LiteralPath "$backup\$(Split-Path $file -Leaf)" -Force }
if ($installed) { [IO.Directory]::Delete($backup) }
Write-Host "DockPilot development preview - $Action complete"
