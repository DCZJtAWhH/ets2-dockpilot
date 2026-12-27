param([string]$Bin, [string]$Scenario='trial')
$ErrorActionPreference = 'Stop'
Set-Location $Bin
$root = & .\trial_host.exe $Scenario
if ($LASTEXITCODE) { throw 'Trial failed' }
$env:LOCALAPPDATA = (Resolve-Path $root).Path
$run = (Get-ChildItem "$root/DockPilot/logs" -Directory).Name
$events = @(& .\dockpilot-diag.exe export $run | ConvertFrom-Json)
$trials = @($events | Where-Object event -eq trial.recording)
$count = if ($Scenario -eq 'trial') { 4 } else { 6 }
if ($trials.Count -ne $count -or ($trials.recording_id | Sort-Object -Unique).Count -ne $count) {
    throw 'Independent repetitions need fresh recordings'
}
$owner = $trials[0]
if ($Scenario -eq 'trial_heavy' -and ($owner.data.cargo_kg -ne 10000 -or
    !($events | Where-Object reason_code -eq STALE_TELEMETRY) -or
    !($events | Where-Object reason_code -eq CORE_LOST))) { throw 'Missing heavy-load interruption evidence' }
if ($LASTEXITCODE -or !$owner.recording_id -or $owner.data.batch_id -ne 7 -or
    !($events | Where-Object reason_code -eq WHEEL_MISSING) -or
    !($events | Where-Object reason_code -eq TRIAL_COMPLETE)) { throw 'Missing trial in diagnostic export' }
$rows = @(& .\dockpilot-replay.exe calibrate $owner.recording_id "$PSScriptRoot/../calibration/surveys/lyon-tradeaux.json" | ConvertFrom-Json)
if ($LASTEXITCODE -or $rows.Count -lt 20 -or $rows[0].run_id -ne $run -or
    $rows[0].attempt_id -ne $owner.attempt_id -or $rows[0].right_rad -ne 0) { throw 'Unlinked recording' }
$completed = $events | Where-Object { $_.event -eq 'control.request' -and $_.reason_code -eq 'TRIAL_COMPLETE' } |
    Select-Object -First 1
if ($completed.data.issued_us -le $rows[-1].captured_us -or !$rows[-1].stop) {
    throw 'Complete only after the final stop was recorded and acknowledged'
}
$brakes = @($events | Where-Object { $_.event -eq 'control.request' -and $_.data.target_brake -eq 1 -and
    $_.data.speed_mps -ne 0 -and $_.data.throttle -eq 0 })
if (!$brakes -or $brakes[0].data.gear -lt 1 -or $brakes[-1].data.gear -gt -1) {
    throw 'Measure service braking after releasing throttle in each direction'
}
$batch = & "$PSScriptRoot/../tools/trial-report.ps1" -Bin $Bin -Batch 7 -Run $run -Source synthetic |
    ConvertFrom-Json
if ($batch.runs.Count -ne $count -or $batch.runs[0].outcome -ne 'TRIAL_COMPLETE' -or
    !$batch.runs[0].released -or !$batch.runs[0].parked -or !$batch.runs[0].commands -or
    !$batch.runs[0].feedback -or $batch.runs[1].released -or $batch.runs[-1].outcome -ne 'PAUSED' -or
    @($rows | Where-Object stop).Count -ne 2) {
    throw 'Missing input evidence or recovery status'
}
if ($batch.runs[0].gaps) {
    if ($Scenario -ne 'trial_heavy' -or $batch.groups.Count -or $batch.pending.Count -ne $count) {
        throw 'An interrupted trace must stay pending'
    }
} elseif (@($batch.groups | Where-Object stops -eq 1).Count -ne 2) {
    throw 'Missing service stops'
} elseif (@($batch.groups | Where-Object min_creep_mps -gt .26).Count -ne 2) {
    throw 'Missing sustained creep in both directions'
}
if (!$batch.runs[0].gaps) {
    $responses = $batch.runs[0].steering_response
    if ($responses.Count -ne 8 -or $responses[0].direction -ne 1 -or $responses[-1].direction -ne -1) {
        throw 'Missing steering steps or centering'
    }
    foreach ($step in $responses) {
        $sent = $events | Where-Object { $_.event -eq 'input.applied' -and $_.data.command_id -eq $step.command_id }
        $actual = $events | Where-Object { $_.event -eq 'input.feedback' -and $_.data.captured_us -eq $step.captured_us }
        $axle = $rows | Where-Object captured_us -eq $step.axle_us
        if (!$sent -or !$actual -or $step.delay_us -le 0 -or $step.feedback_command -ne $actual.data.command_id -or
            !$axle -or $step.axle_delay_us -le 0 -or $step.left_rad -ne $axle.left_rad -or
            $step.right_rad -ne $axle.right_rad -or $step.articulation_rad -ne $axle.articulation_rad) {
            throw 'Unlinked steering response'
        }
        if ($step.target -and ($step.left_rad * $step.target -ge 0 -or $step.right_rad * $step.target -ge 0)) {
            throw 'Missing synthetic countersteer'
        }
    }
}
