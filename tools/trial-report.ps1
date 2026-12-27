param(
    [Parameter(Mandatory)][string]$Bin,
    [Parameter(Mandatory)][long]$Batch,
    [object[]]$Items = @(),
    [string[]]$Run,
    [ValidateSet('synthetic','measured','unknown')][string]$Source = 'unknown',
    [string]$Survey = "$PSScriptRoot/../calibration/surveys/lyon-tradeaux.json"
)
$ErrorActionPreference = 'Stop'
$replay = Join-Path $Bin dockpilot-replay.exe
$pending = @()
$groups = [ordered]@{}
$yard = @()
$seen = @{}
$runs = @()
$responses = @{}
$observed = @{}
function Get-SteeringResponse($trace, $commands) {
    $requests = @{}
    foreach ($command in $commands) {
        if ($command.data.command_id) { $requests[$command.data.command_id] = $command.data }
    }
    $target = 0
    $step = $null
    foreach ($entry in $trace) {
        $d = $entry.data
        if ($entry.event -eq 'input.applied') {
            $active = $d.command_id
            if (!$active) { $target = 0; $step = $null; continue }
            if ($target -eq $d.target_steering) { continue }
            $target = $d.target_steering
            $step = $null
            $request = $requests[$active]
            if (!$request.direction -or $entry.reason_code -or $request.target_steering -ne $target) { continue }
            $step = [ordered]@{
                command_id=$active; direction=$request.direction; target=$target; issued_us=$request.issued_us
                feedback_command=$null; captured_us=$null; delay_us=$null
                axle_us=$null; axle_delay_us=$null
                left_rad=$null; right_rad=$null; articulation_rad=$null
            }
            $step
        } elseif ($step -and $entry.event -eq 'input.feedback' -and !$entry.reason_code -and
            $d.command_id -eq $active -and $d.target_steering -eq $target -and
            $d.captured_us -gt $step.issued_us -and $null -ne $d.steering -and
            [Math]::Abs($target - $d.steering) -le .05) {
            $step.feedback_command = $active
            $step.captured_us = $d.captured_us
            $step.delay_us = $d.captured_us - $step.issued_us
            $step = $null
        }
    }
}
function Measure-AxleResponse($rows, $steps) {
    # Compare against the same recorded sample the core used to issue the step.
    $index = 0
    foreach ($step in $steps) {
        while ($index -lt $rows.Count -and $rows[$index].captured_us -lt $step.issued_us) { $index++ }
        $base = $rows[$index]
        if ($base.captured_us -ne $step.issued_us -or $null -eq $base.axle_angle_rad) { continue }
        $previous = $base
        for ($j = $index + 1; $j -lt $rows.Count; $j++) {
            $row = $rows[$j]
            if ($row.captured_us -ge $step.until_us -or $null -eq $row.axle_angle_rad -or
                $row.captured_us - $previous.captured_us -gt 150000 -or $row.job -ne $base.job -or
                $row.epoch -ne $base.epoch -or $step.direction * $row.speed_mps -le .02) { break }
            $previous = $row
            $left = $row.left_rad - $base.left_rad
            $right = $row.right_rad - $base.right_rad
            if ([Math]::Abs($left) -lt .001 -or [Math]::Abs($right) -lt .001 -or $left * $right -le 0) { continue }
            $step.axle_us = $row.captured_us
            $step.axle_delay_us = $row.captured_us - $step.issued_us
            $step.left_rad = $row.left_rad
            $step.right_rad = $row.right_rad
            $step.articulation_rad = $row.articulation_rad
            break
        }
    }
}
foreach ($game in $Run) {
    $events = @(& "$Bin/dockpilot-diag.exe" export $game | ConvertFrom-Json)
    if ($LASTEXITCODE) { throw "Cannot export $game" }
    foreach ($preflight in $events | Where-Object event -eq trial.preflight) {
        if ($preflight.recording_id) { $observed[[string]$preflight.recording_id] = $game }
    }
    foreach ($event in $events | Where-Object event -eq trial.recording) {
        $p = $event.data
        if ($p.batch_id -ne $Batch) { continue }
        $trace = @($events | Where-Object attempt_id -eq $event.attempt_id)
        $end = $trace | Where-Object event -eq attempt.finished | Select-Object -Last 1
        $feedback = @($trace | Where-Object event -eq input.feedback)
        $commands = @($trace | Where-Object event -eq control.request)
        $park = $trace | Where-Object event -eq safety.parked | Select-Object -Last 1
        $released = $park -and $end -and $feedback.Count -and !$feedback[-1].reason_code -and
            $feedback[-1].seq -gt $end.seq -and $feedback[-1].data.parking_brake
        $steps = @(if (!$events[-1].gaps) { Get-SteeringResponse $trace $commands })
        for ($i = 0; $i -lt $steps.Count; $i++) {
            $steps[$i].until_us = if ($i + 1 -lt $steps.Count) { $steps[$i+1].issued_us } else { $end.mono_us }
        }
        $responses[[string]$event.recording_id] = $steps
        $runs += [ordered]@{run=$game; attempt=$event.attempt_id; recording=$event.recording_id
            test=$p.test_id; outcome=$end.reason_code; parked=[bool]$park; released=[bool]$released
            commands=$commands.Count; feedback=$feedback.Count; steering_response=$steps
            steering_settle_us=@($steps | Where-Object delay_us | ForEach-Object delay_us)
            gaps=$events[-1].gaps}
        $role = if ($p.review) { 'review' } else { 'fit' }
        $item = [ordered]@{test=$p.test_id;start=$p.start_id;kg=$p.cargo_kg;role=$role;first=$p.first
            speed=$p.target_mps;fps=$p.fps;source=$Source;recording=$event.recording_id}
        if (!$released -or $end.reason_code -ne 'TRIAL_COMPLETE' -or $events[-1].gaps -or
            ($trace | Where-Object event -eq recording.failed)) {
            $pending += $item
        } else { $Items += $item }
    }
}
foreach ($item in $Items) {
    $id = [string]$item.recording
    if (!$id) { $pending += $item; continue }
    if ($id -notmatch '^[0-9]+$' -or $seen[$id]) { throw "Invalid or repeated recording $id" }
    $seen[$id] = $true
    if ($item.role -notin 'fit','review') { throw 'Choose fit or review' }
    $source = if ($item.source -in 'measured','synthetic') { $item.source } else { 'unknown' }
    $model = @()
    if ($item.model) { $model += $item.model }
    $rows = @(& $replay calibrate $id $Survey @model | ConvertFrom-Json)
    if ($LASTEXITCODE) { throw "Cannot calibrate $id" }
    $matched = @($rows | Where-Object match -eq matched)
    if (!$matched.Count) { $pending += $item; continue }
    Measure-AxleResponse $rows $responses[$id]
    $direction = 0
    $steady = $null
    $group = $null
    foreach ($row in $rows) {
        if ($row.match -and ($row.match -ne 'matched' -or $null -eq $row.speed_mps)) {
            if ($group -and $row.stop_rejected) { $group.excluded[$row.stop_rejected]++ }
            $steady = $null
            continue
        }
        if ($null -ne $row.speed_mps) {
            $sign = [Math]::Sign([double]$row.speed_mps)
            if ([Math]::Abs($row.speed_mps) -gt .02) { $direction = $sign }
            $key = "$id/$($row.cargo_kg)/$direction"
            if (!$groups.Contains($key)) {
                $groups[$key] = [ordered]@{
                    test=$item.test; start=$item.start; role=$item.role; source=$source
                    run=if ($row.run_id) { $row.run_id } else { $observed[$id] }
                    attempt=$row.attempt_id; recording=$id
                    kg=$row.cargo_kg; direction=$direction; target_mps=$item.speed; fps=$item.fps
                    samples=0; wheels=0; stops=0; worst_m=$null; worst_us=$null
                    delay_us=$null; max_corner_m=$null; max_axle_error_rad=$null
                    min_creep_mps=$null; peak_steer_rad=$null; peak_axle_rad=$null
                    excluded=[ordered]@{}; recapture=@()
                }
            }
            $group = $groups[$key]
            $group.samples++
            if ($null -ne $row.axle_angle_rad) {
                $group.wheels++
                $group.peak_axle_rad = [Math]::Max([double]$group.peak_axle_rad,[Math]::Abs($row.axle_angle_rad))
            }
            if ($null -ne $row.corner_error_m) {
                $group.max_corner_m = [Math]::Max([double]$group.max_corner_m,$row.corner_error_m)
                $group.max_axle_error_rad = [Math]::Max([double]$group.max_axle_error_rad,$row.axle_error_rad)
            }
            if ($null -ne $row.steer_rad -and [Math]::Abs($row.travel_m) -ge .01) {
                $group.peak_steer_rad = [Math]::Max([double]$group.peak_steer_rad,[Math]::Abs($row.steer_rad))
            }
            $v = [Math]::Abs($row.speed_mps)
            if (!$row.travel_m -or $row.reversal -or $row.brake -ne 0 -or $row.parking_brake -ne $false -or
                $v -le .02 -or $row.gear * $sign -le 0) {
                $steady = $null
            } elseif (!$steady -or $row.captured_us - $lastTime -gt 150000 -or $row.captured_us -le $lastTime -or
                $row.epoch -ne $steady.epoch -or $row.job -ne $steady.job -or $row.cargo_kg -ne $steady.cargo_kg -or
                [Math]::Abs($row.speed_mps - $steady.speed_mps) -gt .01) {
                $steady = $row
            } elseif ($row.captured_us - $steady.captured_us -ge 400000) {
                if (!$group.min_creep_mps -or $v -lt $group.min_creep_mps) { $group.min_creep_mps = $v }
            }
            $lastTime = $row.captured_us
        }
        if (!$group) { continue }
        if ($row.stop_rejected) { $group.excluded[$row.stop_rejected]++ }
        if ($row.stop) {
            $group.stops++
            $group.worst_m = [Math]::Max([double]$group.worst_m,$row.stop.distance_m)
            $group.worst_us = [Math]::Max([long]$group.worst_us,[long]$row.stop.duration_us)
            $group.delay_us = [Math]::Max([long]$group.delay_us,[long]$row.stop.delay_us)
        }
    }
    if ($item.yard -or $item.views) {
        $selected = @()
        $missing = @()
        $frames = @()
        if ($item.yard) {
            $frames = @(& $replay yard $id $item.yard | ConvertFrom-Json)
            if ($LASTEXITCODE) { throw "Cannot review yard $id" }
        }
        foreach ($view in $item.views) {
            $frame = $frames | Where-Object {
                $_.view -eq $view -and $_.frame_us -and !$_.paused -and $null -ne $_.speed_mps -and
                [Math]::Abs($_.speed_mps) -le .02 -and $_.arc_status -eq 'complete' -and $_.target_id
            } | Select-Object -First 1
            if ($frame) { $selected += $frame } else { $missing += $view }
        }
        $yard += [ordered]@{recording=$id; selected=$selected; missing=$missing; annotations=$item.annotations
            pending=if (!$item.yard) { 'ground_scale,body_dimensions,independent_reference' } else { $null }}
    }
}
foreach ($g in $groups.Values) {
    if (!$g.direction) { $g.recapture += 'motion' }
    if ($g.wheels -ne $g.samples) { $g.recapture += 'wheels_4_5' }
    if (!$g.stops) { $g.recapture += 'service_stop' }
    if ($null -eq $g.max_corner_m) { $g.recapture += 'body_model_and_reference' }
    if (!$g.min_creep_mps) { $g.recapture += 'steady_creep' }
    if (!$g.peak_steer_rad) { $g.recapture += 'steering' }
}
[ordered]@{batch=$Batch; candidate_only=$true; runs=$runs; groups=@($groups.Values); pending=$pending
    yard=$yard; yard_pending=if (!$yard) { 'ground_scale,body_dimensions,independent_reference' } else { $null }
} | ConvertTo-Json -Depth 15 -Compress
