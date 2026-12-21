param([string]$Bin)
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $Bin
foreach ($scenario in 'parking_steerable', 'parking_unknown_axles') {
    $site = & .\host.exe $scenario
    if ($LASTEXITCODE) { throw "SDK host failed for $scenario" }
    $env:LOCALAPPDATA = Join-Path $Bin $site
    $run = Get-ChildItem "$env:LOCALAPPDATA\DockPilot\logs" -Directory | Select-Object -First 1
    $trace = & .\dockpilot-diag.exe export $run.Name | ConvertFrom-Json
    $steer = $scenario -eq 'parking_steerable'
    $failure = if ($steer) { 'STEERABLE_TRAILER' } else { 'UNKNOWN_TRAILER_AXLES' }
    if ($LASTEXITCODE -or !($trace | Where-Object { $_.event -eq 'attempt.finished' -and $_.reason_code -eq $failure }) -or
        ($trace | Where-Object event -eq 'authorization.granted')) { throw "Unsafe authorization for $scenario" }
    $live = $trace | Where-Object { $_.event -eq 'observation' -and $_.data.trailer_wheels -eq 6 -and $_.recording_id } |
        Select-Object -First 1
    if (!$live) { throw 'Missing recorded trailer observation' }
    $replay = & .\dockpilot-replay.exe replay $live.recording_id | ConvertFrom-Json |
        Where-Object observation_id -eq $live.data.observation_id
    if ($LASTEXITCODE -or !$replay) { throw 'Missing matching replay observation' }
    foreach ($row in $live.data, $replay) {
        if ($row.trailer_config_source -ne 'trailer.0' -or $row.trailer_wheels -ne 6 -or
            $row.trailer_position_mask -ne 63 -or $row.trailer_positions_m.Count -ne 6 -or
            $row.trailer_positions_m[4].index -ne 4 -or $row.trailer_positions_m[4].x -ne -1 -or
            [Math]::Abs($row.trailer_hook_z_m + 5.06578) -gt 0.00001 -or
            [Math]::Abs($row.trailer_mean_z_m - 3.00731) -gt 0.00001 -or
            [Math]::Abs($row.trailer_span_m - 8.07309) -gt 0.00001 -or
            $null -ne $row.axle_z_m -or $null -ne $row.drawbar_m) { throw "Incorrect geometry for $scenario" }
        if ($row.trailer_angle_mask -ne 63 -or $row.trailer_angles_us -ne $row.captured_us -or
            [Math]::Abs($row.trailer_angles_rad[4] - 0.19634954) -gt 0.000001 -or
            [Math]::Abs($row.trailer_angles_rad[5] + 0.09817477) -gt 0.000001) { throw 'Missing synchronized wheel angles' }
        if ($steer) {
            if ($row.trailer_axle_type -ne 'steerable' -or $row.trailer_config_reason -ne 'steerable' -or
                $row.trailer_steer_known_mask -ne 63 -or $row.trailer_steerable_mask -ne 48) { throw 'Lost steering' }
        } elseif ($row.trailer_axle_type -ne 'unknown' -or $row.trailer_config_reason -ne 'missing_steer' -or
                  $row.trailer_steer_known_mask -ne 47 -or $row.trailer_steerable_mask -ne 0) { throw 'Assumed fixed axles' }
    }
}
