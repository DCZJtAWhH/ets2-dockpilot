param([string]$Bin)
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $Bin
$env:LOCALAPPDATA = Join-Path $Bin ("calibration-" + [Guid]::NewGuid())
& .\calibration_fixture.exe
if ($LASTEXITCODE) { throw 'Could not record calibration samples' }
$survey = "$PSScriptRoot/../calibration/surveys/lyon-tradeaux.json"
function Read-Calibration([string]$Id) {
    & .\dockpilot-replay.exe calibrate $Id $survey | ConvertFrom-Json
    if ($LASTEXITCODE) { throw "Calibration failed for $Id" }
}
$rows = @(Read-Calibration 101)
if ($rows[0].wheel_status -ne 'not_subscribed' -or $rows[1].wheel_status -ne 'measured' -or
    $rows[1].wheel_valid -ne 48 -or $rows[1].wheel_subscribed -ne 48 -or
    $rows[1].brake -ne 0 -or $rows[1].parking_brake -ne $false -or $rows[1].throttle -ne 0) {
    throw 'Missing per-frame channel and feedback diagnostics'
}
if ($rows.Count -ne 4 -or $rows[0].match -ne 'matched' -or $null -ne $rows[0].axle_angle_rad -or
    $rows[1].captured_us -ne 200000 -or $rows[1].observation_id -ne 1 -or
    [Math]::Abs($rows[1].axle_angle_rad - .09) -gt .000001 -or
    $null -eq $rows[1].truck_x_m -or [Math]::Abs($rows[1].truck_x_m) -gt .000001 -or
    $null -eq $rows[1].pin_error_m -or $rows[1].pin_error_m -gt .000001 -or
    $rows[2].match -ne 'wrong_rig' -or $rows[3].match -ne 'wrong_rig' -or
    $null -ne $rows[2].axle_angle_rad) { throw 'Unexpected rig match or raw sample alignment' }
foreach ($case in @(@(102,-2,5428.5),@(103,2,10000))) {
    $stops = @(Read-Calibration $case[0] | Where-Object stop)
    $stop = $stops[0].stop
    # The last constant-speed sample precedes the first measured deceleration.
    # Two 100 ms trapezoids contribute 0.15 m and 0.05 m.
    if ($stops.Count -ne 1 -or $stop.start_mps -ne $case[1] -or $stops[0].cargo_kg -ne $case[2] -or
        $stop.delay_us -ne 100000 -or $stop.duration_us -ne 300000 -or
        [Math]::Abs($stop.distance_m - .2) -gt .000001) { throw "Incorrect service stop for $case" }
}
$faults = 'parking brake','epoch','job','pause','throttle','load','missing channel','reversal',
          'release','missing onset','no standstill confirmation','gap','reversal at onset'
function Get-TrialSummary {
    & "$PSScriptRoot/../tools/trial-report.ps1" -Bin $Bin -Batch 9 -Items @(
        @{test=1;start=1;recording='102';source='synthetic';role='fit'},
        @{test=2;start=2;recording='103';source='synthetic';role='review'},
        @{test=3;start=1;recording='110';source='synthetic';role='fit'},
        @{test=4;start=3;kg=9000}
    )
}
$json = Get-TrialSummary
$static = & "$PSScriptRoot/../tools/trial-report.ps1" -Bin $Bin -Batch 10 -Items @(
    @{test=1;start=1;recording='101';source='synthetic';role='fit'}
) | ConvertFrom-Json
if ($static.groups[0].direction -ne 0 -or $static.groups[0].samples -ne 2 -or
    $static.groups[0].wheels -ne 1 -or 'motion' -notin $static.groups[0].recapture) {
    throw 'Stationary measurements disappeared from the report'
}
$report = $json | ConvertFrom-Json
if ($json -cne (Get-TrialSummary) -or $report.groups.Count -ne 3 -or $report.groups[0].direction -ne -1 -or
    $report.groups[0].worst_m -ne .2 -or $report.groups[1].worst_us -ne 300000 -or
    $report.groups[1].role -ne 'review' -or $report.groups[2].excluded.parking_brake -ne 1 -or
    $report.pending[0].test -ne 4) { throw 'Unstable or incorrectly pooled trial report' }
for ($i = 0; $i -lt $faults.Length; $i++) {
    if (Read-Calibration (110 + $i) | Where-Object stop) { throw "Contaminated stop accepted for $($faults[$i])" }
}
foreach ($case in @(@(110,'parking_brake'),@(117,'reversal'),@(121,'sample_gap'),@(120,'unconfirmed'))) {
    if (!(Read-Calibration $case[0] | Where-Object stop_rejected -eq $case[1])) {
        throw "Missing stop exclusion for $case"
    }
}
$arc = @(Read-Calibration 130)
$short = & "$PSScriptRoot/../tools/trial-report.ps1" -Bin $Bin -Batch 10 -Items @(
    @{test=2;start=1;recording='130';source='synthetic';role='fit'}
) | ConvertFrom-Json
if ($short.groups | Where-Object min_creep_mps) { throw 'A short arc is not stable creep' }
if ($arc[1].travel_m -lt .09999 -or $arc[5].travel_m -gt -.09999 -or
    [Math]::Abs($arc[1].steer_rad - [Math]::Atan(.382406)) -gt .000001 -or
    [Math]::Abs($arc[5].steer_rad - [Math]::Atan(.382406)) -gt .000001 -or
    $null -ne $arc[3].steer_rad -or !$arc[4].reversal -or $arc[5].reversal -or
    [Math]::Abs($arc[3].left_rad - .08) -gt .000001 -or
    [Math]::Abs($arc[3].right_rad - .1) -gt .000001) { throw 'Bad turning or reversal measurement' }
$world = Join-Path $env:LOCALAPPDATA 'world.txt'
@'
4 7 1.62.4.2 lyon tradeaux vehicle.volvo.fh_2024 vehicle.scs.box -22408 25932
3.824060 .460763 8 6 0
.5 .8 .25 .15 .6 1 .1
1 10000 .5 1
2 0 2 0 3 1 1 3 0 6 1
0 0 20 15
1 14 8 0 1 1
1 1 -8 0 0 3 5 1.5 .23 1.65
1 400 300
20 20 -18 13
380 20 18 13
380 280 18 -13
20 280 -18 -13
80 80 80 8 2
AXLE1 17 -.5 -.2 .4 .45 .35 .04 .03 -5.065781 1.541647 2.857392 4.622883 .82 .001
'@ | Set-Content -LiteralPath $world -Encoding Ascii
$steps = @(& .\dockpilot-replay.exe calibrate 131 $survey $world | ConvertFrom-Json)
if ($LASTEXITCODE -or $steps[1].world_version -ne 4 -or $steps[1].axle_model -ne 17 -or
    !$steps[1].within_model -or $steps[1].corner_error_m -gt .000001 -or
    $steps[2].within_model -or [Math]::Abs($steps[2].corner_error_m - .04) -gt .000001 -or
    $null -ne $steps[3].within_model -or $null -ne $steps[4].within_model) {
    throw 'Model comparison missed trailer drift or inferred missing steering'
}
$body = $steps[1].overhang_m
if ([Math]::Abs($body.truck_front - 1.17594) -gt .00001 -or $body.truck_rear -ne 1 -or
    [Math]::Abs($body.trailer_front - 7.607428) -gt .00001 -or
    [Math]::Abs($body.trailer_rear - 1.311336) -gt .00001) {
    throw 'Overhang must use the outermost physical axles and the measured body envelope'
}
& .\dockpilot-replay.exe calibrate 132 $survey $world | Out-Null
if (!$LASTEXITCODE) { throw 'Compared motion with a different recorded world version' }
$candidate = Join-Path $env:LOCALAPPDATA 'DockPilot/candidate'
$map = Join-Path $candidate 'world.txt'
(Get-Content $world -Raw).Replace('lyon','test') | Set-Content $map -Encoding Ascii
foreach ($start in 0,2) {
    $yard = @(& .\dockpilot-replay.exe yard (140 + $start) $candidate | ConvertFrom-Json)
    $count = if ($start) { 12 } else { 9 }
    if ($LASTEXITCODE -or $yard.Count -ne $count -or $yard[0].world_reason -ne 'clear' -or
        $yard[0].target_id -ne 1 -or [Math]::Abs($yard[0].truck_x_m - $start + .1) -gt .000001 -or
        $yard[0].occupancy[0].kind -ne 'fixed' -or $yard[1].occupancy[1].kind -ne 'occupied' -or
        $yard[2].moving -ne 1 -or $yard[3].moving -ne 0 -or $yard[3].world_reason -ne 'blocked' -or
        $yard[4].occupancy[1].kind -ne 'unknown' -or $yard[4].world_reason -ne 'blocked' -or
        [Math]::Abs($yard[4].intrusion_m - 2.7) -gt .00001) { throw "Incorrect yard reconstruction from $start" }
    if ($null -ne $yard[0].sweep_clear -or $yard[3].sweep_clear -ne $false -or
        $null -ne $yard[5].sweep_clear -or !$yard[6].sweep_clear -or
        $yard[6].sweep_min_m -le $yard[6].required_m) { throw "Invalid swept clearance from $start" }
    if (!$start -and (!$yard[7].sweep_clear -or $yard[8].world_reason -ne 'clear' -or $null -ne $yard[8].sweep_clear)) {
        throw 'A 250 ms gap in images must invalidate the sweep despite 150 ms between samples'
    }
    if ($start -and (!$yard[7].sweep_clear -or ($yard[8..10] | Where-Object {
        $_.world_reason -ne 'clear' -or $null -ne $_.sweep_clear
    }))) { throw 'Swept through dropped steering, reversal or pause between frames' }
    if ($start -and ($yard[11].sweep_clear -ne $false -or $yard[11].corner_error_m -lt .03999)) {
        throw 'Missed a measured intermediate trailer deviation beyond the sweep allowance'
    }
}
(Get-Content $map -Raw).Replace('.6 1 .1','.001 1 .1') | Set-Content $map -Encoding Ascii
$limit = @(& .\dockpilot-replay.exe yard 150 $candidate | ConvertFrom-Json)
if ($LASTEXITCODE -or $limit[1].world_reason -ne 'clear' -or $limit[1].sweep_clear -ne $false) {
    throw 'Small corner error cannot excuse a measured articulation beyond the reverse limit'
}
# Six known Lyon arcs in a synthetic fixed view, with the front pair to the south.
$profile = Join-Path $candidate 'profile.txt'
(Get-Content $profile -Raw).Replace('400 300','1920 1080') | Set-Content $profile -Encoding Ascii
$prefix = (Get-Content $world)[0..6]
$axle = (Get-Content $world | Select-String '^AXLE1').Line
@($prefix
  '1 1 -8 0 -1.57079633 3 5 1.41 .32 1.65'
  '1 1920 1080'
  '0 0 -28 9.878'
  '1900 0 19.5 9.878'
  '1900 400 19.5 -22.642'
  '0 400 -28 -22.642'
  '80 80 80 8 2'
  $axle) | Set-Content $map -Encoding Ascii
$lyon = @(& .\dockpilot-replay.exe yard 160 $candidate | ConvertFrom-Json)
if ($LASTEXITCODE -or $lyon.Count -ne 2 -or $lyon[0].target_id -ne 1 -or
    $lyon[0].arc_status -ne 'complete' -or [Math]::Abs($lyon[0].target_rad + 1.57079633) -gt .001 -or
    $lyon[1].arc_status -ne 'partial' -or $lyon[1].target_id -or $null -ne $lyon[1].occupancy) {
    throw 'Lyon requires a complete projected outline, even with just one mapped bay'
}
$review = & "$PSScriptRoot/../tools/trial-report.ps1" -Bin $Bin -Batch 8 -Items @(
    @{test=5;start=2;recording='160';source='synthetic';role='review';yard=$candidate;views=@(1,2)
      annotations=@{landmarks='shutter';adjacent='unknown';occlusion='left';temporary='unknown'}}
) | ConvertFrom-Json
if ($review.yard[0].selected.Count -ne 1 -or $review.yard[0].selected[0].observation_id -ne 1 -or
    $review.yard[0].missing[0] -ne 2 -or $review.yard[0].annotations.landmarks -ne 'shutter') {
    throw 'Expected only the complete verified stationary view and a missing-view entry'
}
