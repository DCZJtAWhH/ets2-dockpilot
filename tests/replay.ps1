param([string]$Bin)
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $Bin
$root = & .\host.exe record
if ($LASTEXITCODE) { throw 'record host failed' }
$env:LOCALAPPDATA = Join-Path $Bin $root
$folder = Join-Path $env:LOCALAPPDATA 'DockPilot\recordings'
$attempt = Get-ChildItem -LiteralPath $folder -Filter '*.dpr' | Select-Object -First 1
if (!$attempt) { throw 'missing recorded attempt' }
$data = & .\dockpilot-replay.exe replay $attempt.BaseName | ConvertFrom-Json
if ($LASTEXITCODE -or $data[0].speed_mps -ne -2.5 -or $data[0].truck_y_m -ne -21.5 -or
    $data[0].sim_time -ne 42000 -or $data[0].visual_reason -ne 'no_frame' -or
    $data[0].destination_city -ne 'city' -or $data[0].destination_company -ne 'company') {
    throw 'did not reproduce the SDK sample'
}
$run = Get-ChildItem (Join-Path $env:LOCALAPPDATA 'DockPilot\logs') -Directory | Select-Object -First 1
$timeline = & .\dockpilot-diag.exe export $run.Name $attempt.BaseName
$events = @($timeline | ForEach-Object { $_ | ConvertFrom-Json })
$obs = $events | Where-Object event -eq 'observation' | Select-Object -First 1
if ($null -ne $obs.attempt_id -or $obs.recording_id -ne $attempt.BaseName -or
    $obs.data.subscribed -ne 511 -or $obs.data.available -ne 511 -or $obs.data.marker_threshold -ne 0.65) {
    throw 'missing instrumentation or confused recording with driving request'
}
if ($LASTEXITCODE -or $obs.data.truck_y_m -ne -21.5 -or $obs.data.visual_reason -ne 'no_frame' -or
    $obs.sim_time -ne 42000 -or $events[-1].result -ne 'observed' -or $events[-1].gaps -ne 0 -or
    ($timeline -match 'destination_city|destination_company')) {
    throw 'observation did not survive privacy-filtered export'
}
$other = Join-Path $folder '123.dpr'
Set-Content -LiteralPath $other -Value 'invalid'
& .\dockpilot-replay.exe replay 123
if (!$LASTEXITCODE) { throw 'invalid recording accepted' }
& .\dockpilot-replay.exe clear $attempt.BaseName
if ($LASTEXITCODE -or (Test-Path -LiteralPath $attempt.FullName) -or !(Test-Path -LiteralPath $other) -or
    !(Test-Path -LiteralPath (Join-Path $env:LOCALAPPDATA 'DockPilot\logs'))) {
    throw 'clear did not isolate one attempt'
}

$images = & .\observe_test.exe
if ($LASTEXITCODE) { throw 'synthetic recording failed' }
$env:LOCALAPPDATA = Join-Path $Bin $images
$tool = Join-Path $Bin 'dockpilot-replay.exe'
Set-Location -LiteralPath $env:LOCALAPPDATA
& $tool frame 42 2
if ($LASTEXITCODE -or !(Test-Path '42-2.png')) { throw 'image extraction failed' }
& $tool frame 42 2
if (!$LASTEXITCODE) { throw 'overwrote existing file' }
$rows = @(& $tool replay 42 | ConvertFrom-Json)
if ($LASTEXITCODE -or !$rows[1].accepted -or $rows[2].visual_reason -ne 'ambiguous') {
    throw 'image replay failed'
}
if ($rows[5].visual_reason -ne 'old_prompt' -or $rows[5].accepted -or $rows[5].job_id -ne 3 -or
    $rows[6].prompt -ne 'none' -or $rows[6].accepted -or $rows[7].visual_reason -ne 'no_marker') {
    throw 'task change, prompt disappearance or occlusion was lost'
}
Rename-Item -LiteralPath 'DockPilot\profile\profile.txt' -NewName 'old.txt'
$again = @(& $tool replay 42 | ConvertFrom-Json)
if ($LASTEXITCODE -or $again[1].accepted -or !$again[1].original_accepted -or
    $again[5].original_prompt -ne 'acceptance' -or $again[6].original_prompt -ne 'none' -or
    $again[1].original_marker_x_px -lt 58 -or $again[2].original_candidates -ne 2) {
    throw 'losing calibration must not erase original evidence'
}
