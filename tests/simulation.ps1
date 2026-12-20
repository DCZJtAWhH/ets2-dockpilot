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
    !($rows.event -contains 'input.applied') -or !($rows.event -contains 'input.feedback') -or
    $row.data.authorization_id -ne 1000000 -or $rows[-1].result -ne 'incomplete' -or $rows[-1].gaps -ne 0) {
    throw 'Missing unsafe route evidence'
}
