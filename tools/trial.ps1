param(
    [Parameter(Mandatory)][ValidateSet('Verify','Bindings','Start','Capture','Stop','Prepare','Standby')][string]$Action,
    [string]$Game, [string]$Profiles, [datetime]$Saved,
    [string]$GameLog = (Join-Path ([Environment]::GetFolderPath('MyDocuments')) 'Euro Truck Simulator 2/game.log.txt'),
    [string]$Bin = "$PSScriptRoot/../build/vs/Release",
    [string]$Plan, [switch]$Confirmed
)
$ErrorActionPreference = 'Stop'
$root = Join-Path $env:LOCALAPPDATA DockPilot
$capture = Join-Path $root trial.capture
$trial = Join-Path $root trial.txt
function Get-TestSlot {
    if (!$Profiles -or !$Saved) { throw 'Specify Profiles and Saved' }
    $slots = @(Get-ChildItem -LiteralPath $Profiles -Directory | ForEach-Object {
        Get-ChildItem -LiteralPath (Join-Path $_.FullName save) -Directory -ErrorAction Ignore |
            Where-Object Name -match '^[0-9]+$' | ForEach-Object {
                Get-Item -LiteralPath "$($_.FullName)/info.sii" -ErrorAction Ignore
            }
    } | Where-Object { $_.LastWriteTime.ToString('yyyyMMddHHmmss') -eq $Saved.ToString('yyyyMMddHHmmss') })
    if ($slots.Count -ne 1) { throw 'AMBIGUOUS_SAVE' }
    $slot = $slots[0].Directory
    "$($slot.Parent.Parent.Name)/save/$($slot.Name)"
}
function Confirm-Loaded {
    $slot = Get-TestSlot
    $last = Get-Content -LiteralPath $GameLog -Encoding UTF8 | Select-String 'Loading save\.' | Select-Object -Last 1
    if (!$last -or !$last.Line.EndsWith("/profiles/$slot/game.sii")) { throw 'WRONG_SAVE' }
    $slot
}
if ($Action -eq 'Verify') { Confirm-Loaded; return }
if ($Action -eq 'Standby' -and (Test-Path -LiteralPath "$root/trial.ready")) {
    Remove-Item -LiteralPath "$root/trial.ready"
}
if ($Action -eq 'Stop') {
    foreach ($file in $trial,$capture,"$root/trial.ready","$root/trial.target") {
        if (Test-Path -LiteralPath $file) { Remove-Item -LiteralPath $file }
    }
    return
}
function Confirm-Bindings($slot) {
    $profile = $slot.Split('/')[0]
    $controls = Join-Path (Split-Path $GameLog) "steam_profiles/$profile/controls.sii"
    $mapping = Get-Content -LiteralPath $controls
    $devices = @($mapping | Where-Object { $_ -match '\bdevice\s+(\w+)\s+.*dockpilot' })
    if ($devices.Count -ne 1 -or $devices[0] -notmatch '\bdevice\s+(\w+)\s+') { throw 'UNVERIFIED_BINDINGS' }
    $device = $Matches[1]
    $required = @{steering='input j_steer';throttle='input j_throttle';brake='input j_brake'
        up='mix gearup';down='mix geardown';park='mix parkingbrake'}
    foreach ($key in $required.Keys) {
        $lines = @($mapping | Where-Object { $_ -match "\b$device\.$key\b" })
        if ($lines.Count -ne 1 -or $lines[0] -notmatch "\b$($required[$key])\s") {
            throw "UNVERIFIED_BINDINGS $key"
        }
    }
}
if ($Action -eq 'Bindings') {
    $slot = Get-TestSlot
    Confirm-Bindings $slot
    [pscustomobject]@{slot=$slot.Split('/')[-1];bindings='FILE_CHECK_PASSED'}
    return
}
if (!$Game) { throw 'Specify the ETS2 installation directory' }
$exe = Join-Path $Game 'bin/win_x64/eurotrucks2.exe'
$plugins = Join-Path $Game 'bin/win_x64/plugins'
foreach ($file in 'dockpilot.dll','dockpilot-core.exe','opencv_world4120.dll') {
    if ((Get-FileHash -LiteralPath "$plugins/$file").Hash -ne (Get-FileHash -LiteralPath "$Bin/$file").Hash) {
        throw "VERSION_MISMATCH $file"
    }
}
if ((Get-PSDrive -Name (Get-Item $env:LOCALAPPDATA).PSDrive.Name).Free -lt 2GB) { throw 'LOW_DISK' }
New-Item -ItemType Directory -Force -Path $root | Out-Null
$gameProcess = @(Get-Process -Name eurotrucks2 -ErrorAction Ignore)
if ($gameProcess.Count -gt 1 -or ($gameProcess -and $gameProcess[0].Path -ne $exe)) { throw 'AMBIGUOUS_GAME' }
if ($Action -eq 'Prepare') {
    if ($gameProcess -or !$Confirmed -or !$Plan) { throw 'Require exit, explicit confirmation and plan' }
    $slot = Get-TestSlot
    Confirm-Bindings $slot
    $line = (Get-Content -LiteralPath $Plan -Raw).Trim()
    if ($line -notmatch '^M4( [-.0-9]+){15}$') { throw 'INVALID_TRIAL' }
    Set-Content -LiteralPath "$root/trial.target" -Encoding Ascii -Value $slot
    Set-Content -LiteralPath $trial -Encoding Ascii -Value $line
    return
}
if ($Action -eq 'Start' -and !$gameProcess) {
    $steam = Get-ItemProperty 'HKCU:/Software/Valve/Steam/ActiveProcess'
    if (!$steam.ActiveUser -or (Get-Process -Id $steam.pid).Name -ne 'steam') { throw 'STEAM_LOGIN_REQUIRED' }
    Start-Process 'steam://rungameid/227300'
    return
}
if (!$gameProcess) { throw 'GAME_NOT_RUNNING' }
$run = $gameProcess[0].StartTime.ToFileTimeUtc()
$core = @(Get-Process -Name dockpilot-core -ErrorAction Ignore | Where-Object Path -eq "$plugins/dockpilot-core.exe".Replace('/','\'))
if ($core.Count -ne 1) { throw 'CORE_NOT_READY' }
if ($Action -eq 'Start') { return }
$slot = Confirm-Loaded
if ((Get-Item $GameLog).LastWriteTime -lt $gameProcess[0].StartTime) { throw 'STALE_LOG' }
if ($Action -eq 'Capture') {
    Set-Content -LiteralPath $capture -Value $run -Encoding Ascii
    return
}
$peer = $core[0].StartTime.ToFileTimeUtc()
$sample = Get-ChildItem "$root/logs/$run/core-$peer-*.jsonl" | Sort-Object LastWriteTimeUtc |
    Get-Content -Encoding UTF8 |
    Select-String '"event":"trial.preflight"' | Select-Object -Last 1 | ConvertFrom-Json
if (!$sample -or $sample.recording_id -notmatch '^[1-9][0-9]*$' -or $sample.reason_code -or
    [Math]::Abs(([datetime]::UtcNow - [datetime]::Parse($sample.utc).ToUniversalTime()).TotalSeconds) -gt 3) {
    throw "READ_ONLY $($sample.reason_code)"
}
$file = [IO.File]::Open("$root/recordings/$($sample.recording_id).dpr", 'Open', 'Read', 'ReadWrite')
try {
    $header = New-Object byte[] 8
    if ($file.Length -lt 808 -or $file.Read($header,0,8) -ne 8 -or
        [Text.Encoding]::ASCII.GetString($header,0,4) -cnotin 'DPRA','DPRC' -or
        [BitConverter]::ToUInt32($header,4) -ne 744) { throw 'INVALID_RECORDING' }
} finally { $file.Dispose() }
if ($Confirmed -and (Test-Path -LiteralPath $trial)) {
    if ((Get-Content -LiteralPath "$root/trial.target") -ne $slot) { throw 'WRONG_SAVE' }
    Confirm-Bindings $slot
    $p = (Get-Content -LiteralPath $trial).Split(' ')
    $data = $sample.data
    Set-Content -LiteralPath "$root/trial.ready" -Encoding Ascii -Value "$run $($p[1]) $($p[2]) $($data.sample_epoch) $($data.sample_job) $peer"
}
$sample
