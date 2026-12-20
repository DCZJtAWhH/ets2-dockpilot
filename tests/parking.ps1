param([string]$Bin)
$ErrorActionPreference = 'Stop'
Set-Location $Bin
$folder = & .\host.exe parking_catalog
if ($LASTEXITCODE -ne 0) { throw 'Closed loop attempt failed' }
$env:LOCALAPPDATA = Join-Path $Bin $folder
$run = Get-ChildItem "$env:LOCALAPPDATA\DockPilot\logs" -Directory | Select-Object -First 1
$events = & .\dockpilot-diag.exe export $run.Name | ConvertFrom-Json
$id = ($events | Where-Object event -eq 'attempt.requested' | Select-Object -First 1).attempt_id
$raw = & .\dockpilot-diag.exe export $run.Name $id
$trace = $raw | ConvertFrom-Json
$request = $trace | Where-Object event -eq 'attempt.requested' | Select-Object -First 1
$site = $trace | Where-Object { $_.event -eq 'observation' -and $_.attempt_id -eq $id -and
    $_.data.depot_id -eq 105 -and $_.data.rig_id -eq 21 -and $_.data.world_version -eq 5 -and $_.data.vision_us -gt 0 }
if (!$site -or $false -ne $request.data.debug_recording -or $request.data.job_id -ne 1) {
    throw 'Missing attempt and performance dimensions'
}
if ($LASTEXITCODE -ne 0 -or !$id -or $trace[-1].result -ne 'completed' -or $trace[-1].gaps -ne 0 -or
    $trace[-1].first_anomaly -or $trace[-1].final_reason -ne 'COMPLETED') { throw 'Wrong completion summary' }
$finished = @($trace | Where-Object event -eq 'attempt.finished')
$recognized = $trace | Where-Object { $_.event -eq 'observation' -and $_.data.accepted }
$parked = $trace | Where-Object event -eq 'safety.parked'
$plan = $trace | Where-Object { $_.event -eq 'maneuver' -and $_.data.plan_id -and $_.data.reference_mps }
if (!($recognized.data.parking_brake -contains $true) -or !$parked.data.connected -or !$parked.data.parking_brake -or !$plan -or
    $finished.Count -ne 1 -or $finished[0].level -ne 'info' -or $finished[0].mono_us -lt $parked.mono_us -or
    ($raw -match 'host-parking|\.png|SIM_KEYS|company')) { throw 'Missing or unsafe parking evidence' }
$moved = $trace | Where-Object { $_.event -eq 'control.request' -and
    $_.mono_us -gt $recognized[0].mono_us -and ($_.data.direction -or $_.data.target_throttle) }
if ($moved) { throw 'Motion after acceptance' }
$observations = ($trace | Where-Object event -eq 'observation').data.observation_id
foreach ($decision in ($trace | Where-Object event -eq 'maneuver')) {
    if ($observations -notcontains $decision.data.observation_id) { throw 'Missing decision observation' }
}
if ($trace | Where-Object { $_.event -eq 'control.request' -and
        ($_.data.view -eq 0 -or $_.data.requested_view -eq 0) }) { throw 'Unknown view must be null' }
$env:LOCALAPPDATA = Join-Path $env:LOCALAPPDATA 'lost-plugin'
$lost = New-Item -ItemType Directory -Path (Join-Path $env:LOCALAPPDATA ("DockPilot\logs\" + $run.Name)) -Force
Get-ChildItem $run.FullName -Filter "core-*.jsonl" | Copy-Item -Destination $lost.FullName
$unknown = & .\dockpilot-diag.exe export $run.Name $id | ConvertFrom-Json
if ($unknown[-1].result -ne 'unknown' -or $unknown[-1].unknown_attempts -ne 1) {
    throw 'Formal attempt with no plugin terminal must be unknown'
}
