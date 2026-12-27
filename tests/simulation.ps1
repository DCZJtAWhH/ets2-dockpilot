param([string]$Bin)
$ErrorActionPreference = 'Stop'
$env:LOCALAPPDATA = Join-Path $Bin ("simulation-" + [guid]::NewGuid())
& "$Bin/simulation_test.exe" trace
if ($LASTEXITCODE) { throw 'Simulated attempt failed' }
$rows = & "$Bin/dockpilot-diag.exe" export 17 1000000 | ConvertFrom-Json
if ($LASTEXITCODE) { throw 'Could not export the attempt' }
$row = $rows | Where-Object event -eq 'maneuver' | Select-Object -First 1
if ($row.reason_code -ne 'NO_SAFE_PLAN' -or $row.stage -ne 'M5' -or
    $row.data.nodes -lt 1 -or $row.data.collision_rejects -lt 1 -or
    $null -ne $row.data.reference_mps -or $null -ne $row.data.progress_m -or
    $row.data.available_m -le $row.data.required_m -or $row.data.trailer_x_m -ne 8 -or
    $row.data.plan_id -ne 1 -or $row.data.observation_id -ne $row.data.captured_us -or $row.data.command_id -ne 1 -or
    $row.data.plan_observation_id -ne $row.data.observation_id -or $row.data.plan_trailer_x_m -ne 8 -or
    !($rows.event -contains 'input.applied') -or !($rows.event -contains 'input.feedback') -or
    $row.data.authorization_id -ne 1000000 -or $rows[-1].result -ne 'incomplete' -or $rows[-1].gaps -ne 0) {
    throw 'Missing unsafe route evidence'
}
$command = & "$Bin/simulation_test.exe" superseded
if ($LASTEXITCODE) { throw 'Planning observation was not retained before the next poll' }
$trace = & "$Bin/dockpilot-diag.exe" export 18 | ConvertFrom-Json
$origin = @($trace | Where-Object { $_.event -eq 'observation' -and $_.data.observation_id -eq 2 })
$moves = @($trace | Where-Object event -eq 'maneuver')
$move = $moves[0].data
if ($LASTEXITCODE -or $origin.Count -ne 1 -or $moves.Count -ne 1 -or
    $move.command_id -ne $command -or $move.observation_id -ne 3 -or $move.trailer_x_m -ne 7.95 -or
    $move.plan_id -ne 1 -or $move.plan_observation_id -ne 2 -or
    $move.plan_captured_us -ne $origin[0].data.captured_us -or
    $move.plan_truck_x_m -ne 14.6 -or $move.plan_trailer_x_m -ne 8) {
    throw 'Tracking lost the original planning pose or invented a command for the superseded hold'
}

$env:DOCKPILOT_RECORD = '0'
$command = & "$Bin/simulation_test.exe" superseded replan
if ($LASTEXITCODE) { throw 'Could not replan between polls' }
$trace = & "$Bin/dockpilot-diag.exe" export 19 | ConvertFrom-Json
$plans = @($trace | Where-Object event -eq 'plan')
$moves = @($trace | Where-Object event -eq 'maneuver')
if ($LASTEXITCODE -or $plans.Count -ne 2 -or $moves.Count -ne 1 -or
    $moves[0].data.command_id -ne $command -or $moves[0].data.plan_id -ne 2 -or
    $plans[0].data.plan_trailer_x_m -ne 8 -or $plans[1].data.plan_trailer_x_m -ne 7.95) {
    throw 'Expected both plan starts and only the second hold to have a command'
}
foreach ($index in 1,2) {
    $plan = $plans[$index - 1]
    $data = $plan.data
    if ($plan.stage -ne 'M5' -or $data.authorization_id -ne $plan.attempt_id -or
        $data.plan_id -ne $index -or $data.plan_observation_id -ne 2 * $index -or
        $data.target_id -ne 1 -or $data.search_stage -lt 1 -or $data.nodes -lt 1 -or $data.planning_us -lt 1 -or
        $null -ne $data.command_id -or $null -ne $data.issued_us) {
        throw 'Missing search evidence or invented command for a plan'
    }
}
$export = & "$Bin/dockpilot-diag.exe" export 19 $trace[0].attempt_id
$trace = $export | ConvertFrom-Json
$trigger = @($trace | Where-Object { $_.event -eq 'observation' -and $_.data.observation_id -eq 3 })
if ($LASTEXITCODE -or $trigger.Count -ne 1 -or $trigger[0].data.world_reason -ne 'blocked' -or
    $trigger[0].reason_code -ne 'BLOCKED' -or $trace[-1].first_anomaly -ne 'BLOCKED' -or
    $null -ne $trigger[0].data.command_id -or $moves[0].data.observation_id -ne 4) {
    throw 'A transient obstruction must preserve its original observation before the next poll'
}
$requests = @($trace | Where-Object event -eq 'control.request')
$history = $trigger[0].data.context
if ($requests.Count -ne 3 -or $null -ne $requests[1].data.target_brake -or
    $null -ne $requests[1].data.issued_us -or $null -ne $requests[1].data.direction -or
    $history.Count -ne 1 -or $history[0].seq -ne $requests[1].seq -or
    $history[0].target_brake -ne 1 -or $requests[2].data.target_brake -ne 1 -or
    @($trace | Where-Object { $_.data.context }).Count -ne 1) {
    throw 'The first blocked observation must restore the sparse request once and preserve the next hold'
}
$export | Set-Content -LiteralPath "$env:LOCALAPPDATA/replan.jsonl" -Encoding Ascii
$group = (& "$PSScriptRoot/../tools/report.ps1" -Exports $env:LOCALAPPDATA | ConvertFrom-Json).groups[0]
if ($group.planning_us.count -ne 2 -or $group.replans.max -ne 1 -or $null -ne $group.observation_to_apply_us) {
    throw 'Expected one timing per plan and one replan before the first poll'
}

$command = & "$Bin/simulation_test.exe" superseded recovery
if ($LASTEXITCODE) { throw 'Missing recovery observation before the next poll' }
$attempt = (& "$Bin/dockpilot-diag.exe" export 20 | ConvertFrom-Json)[0].attempt_id
$export = & "$Bin/dockpilot-diag.exe" export 20 $attempt
$trace = $export | ConvertFrom-Json
$trigger = @($trace | Where-Object { $_.event -eq 'observation' -and $_.data.observation_id -eq 3 })
$recovery = @($trace | Where-Object event -eq 'recovery')
$moves = @($trace | Where-Object event -eq 'maneuver')
$data = $recovery[0].data
if ($LASTEXITCODE -or $trigger.Count -ne 1 -or $recovery.Count -ne 1 -or
    $recovery[0].stage -ne 'M5' -or $recovery[0].reason_code -ne 'DEVIATION' -or
    $trace[-1].first_anomaly -ne 'DEVIATION' -or $data.observation_id -ne 3 -or
    $data.captured_us -ne $trigger[0].data.captured_us -or $data.lateral_m -ne .6 -or $data.trailer_y_m -ne .6 -or
    $data.plan_id -ne 1 -or $data.plan_observation_id -ne 2 -or $data.retries -ne 1 -or
    $null -ne $data.command_id -or $null -ne $data.issued_us -or $null -ne $data.direction -or
    $moves.Count -ne 1 -or $moves[0].data.command_id -ne $command -or $moves[0].data.plan_id -ne 2 -or
    $moves[0].data.observation_id -ne 4 -or @($trace | Where-Object event -eq 'plan').Count -ne 2) {
    throw 'Recovery must preserve the original deviation without creating another plan or command'
}
$export | Set-Content -LiteralPath "$env:LOCALAPPDATA/replan.jsonl" -Encoding Ascii
$group = (& "$PSScriptRoot/../tools/report.ps1" -Exports $env:LOCALAPPDATA | ConvertFrom-Json).groups[0]
if ($group.planning_us.count -ne 2 -or $group.replans.max -ne 1 -or $group.max_retries.max -ne 1 -or
    $null -ne $group.observation_to_apply_us) {
    throw 'Recovery distorted planning counts, retry evidence or command timing'
}
