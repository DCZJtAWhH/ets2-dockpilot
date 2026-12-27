param([string]$Bin)
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $Bin
$tool = Join-Path $PSScriptRoot '../tools/report.ps1'
$exports = (New-Item -ItemType Directory -Path ("report-" + [guid]::NewGuid())).FullName

$probe = & .\host.exe probe
if ($LASTEXITCODE) { throw 'probe failed' }
$env:LOCALAPPDATA = Join-Path (Get-Location) $probe
$run = Get-ChildItem "$env:LOCALAPPDATA\DockPilot\logs" -Directory | Select-Object -First 1
$attempt = Get-ChildItem $run.FullName -Filter 'plugin-*.jsonl' | Get-Content | ConvertFrom-Json |
    Where-Object event -eq 'attempt.requested'
& .\dockpilot-diag.exe export $run.Name $attempt.attempt_id | Set-Content "$exports/probe.jsonl" -Encoding Ascii
if ($LASTEXITCODE) { throw 'export failed' }
Copy-Item "$exports/probe.jsonl" "$exports/duplicate.jsonl"
$report = & $tool -Exports $exports | ConvertFrom-Json
$group = $report.groups[0]
if ($report.groups.Count -ne 1 -or $group.attempts -ne 1 -or $group.rejected -ne 1 -or
    $group.failures.M1_DISABLED -ne 1 -or $group.game_build -ne '1.62.0.65535' -or
    $group.gaps -ne 0 -or $group.duration_ms.count -ne 1 -or $null -ne $group.rig_id -or $null -ne $group.replans -or
    $null -ne $group.max_overshoot_m) {
    throw 'real rejected attempt was lost, duplicated or misclassified'
}

function Write-Attempt([int]$Id, $Result, $Reason, $Depot, $Debug = $false, $Gaps = 0, $Job = $Id, $Lost = $false, $Build = '1.62.4.2') {
    function New-Event($Name, $Time, $Data = @{}, $Source = 'plugin') {
        if ($Source -eq 'plugin') {
            $Data.peer_instance_id = '1'
            if ($Name -ne 'attempt.requested' -and $Result -eq 'completed') { $Data.authorization_id = $Id }
        }
        @{
            schema_version=1; process=$Source; run_id='700'; attempt_id=$Id; mono_us=$Time; seq=$Time
            game_build=$Build; mod_version='2.0'; event=$Name; data=$Data; instance_id='1'
            reason_code=if ($Name -in 'attempt.finished','authorization.revoked','input.cleared') { $Reason } else { '' }
        } | ConvertTo-Json -Compress
    }
    @(
        New-Event attempt.requested 1000 @{debug_recording=$Debug}
        New-Event observation 1100 @{job_id=$Job;target_id=1;depot_id=$Depot;rig_id=77;world_version=5;vision_us=2500} core
        if ($Result -ne 'rejected') {
            New-Event authorization.granted 1200 @{authorization_id=$Id}
            New-Event observation 1240 @{observation_id=7;captured_us=1220;frame_us=1230;job_id=$Job
                target_id=1;world_version=5;depot_id=$Depot;rig_id=77} core
            New-Event maneuver 1270 @{command_id=6;authorization_id=$Id;observation_id=7;captured_us=1220
                issued_us=1260;plan_id=4;planning_us=320;retries=2;overshoot_m=0} core
            New-Event control.request 1300 @{command_id=6;authorization_id=$Id;captured_us=1250} core
            if ($Reason -eq 'CORE_LOST') { New-Event authorization.revoked 2100 @{authorization_id=$Id} }
            New-Event input.applied 2600 @{command_id=6;peer_instance_id='1';authorization_id=$Id}
            New-Event input.applied 2700 @{command_id=6;peer_instance_id='1';authorization_id=$Id}
            New-Event maneuver 2900 @{plan_id=4;planning_us=320;retries=2
                overshoot_m=if ($Reason -eq 'EXPIRED') { .12 }} core
        }
        if ($Result -eq 'completed') {
            New-Event input.motion 2950 @{command_id=6;captured_us=2920;connected=$true;parking_brake=$false
                speed_mps=-.15;gear=-1}
            New-Event observation 3100 @{job_id=$Job;target_id=1;accepted=$true;prompt='acceptance';depot_id=$Depot
                captured_us=3000;frame_us=3050;world_reason='clear';available_m=2;required_m=.5
                rig_id=77;world_version=5;parking_brake=$true;connected=$true;speed_mps=0} core
            if ($Lost) { New-Event observation 3150 @{job_id=$Job;target_id=2;accepted=$false;depot_id=101;world_version=6} core }
            New-Event safety.parked 3200 @{parking_brake=$true;speed_mps=0;connected=$true;captured_us=3180}
            New-Event authorization.revoked 3300
            New-Event input.cleared 3400
        }
        if ($Reason -eq 'EXPIRED') { New-Event takeover.requested 3100 }
        if ($Result -eq 'takeover') { New-Event takeover.player 3400 }
        if ($Result -ne 'unknown') { New-Event attempt.finished 4000 }
        @{schema_version=1;run_id='700';event='summary';result=$Result;gaps=$Gaps;final_reason=$Reason} |
            ConvertTo-Json -Compress
    ) | Set-Content -LiteralPath "$exports/$Id.jsonl" -Encoding Ascii
}

Write-Attempt 1 incomplete EXPIRED 10 $false 2
Write-Attempt 2 takeover BRAKE 10
Write-Attempt 3 completed COMPLETED 10 $true
Write-Attempt 4 unknown $null 20 $false 1
$report = & $tool -Exports $exports | ConvertFrom-Json
$group = $report.groups | Where-Object { $_.depot_id -eq 10 -and $_.debug_recording -eq $false }
if ($report.groups.Count -ne 4 -or $group.rig_id -ne 77 -or $group.world_version -ne 5 -or
    $group.takeover_requests -ne 1 -or $group.player_takeovers -ne 1 -or $group.takeover_rate -ne .5 -or
    $group.timeouts -ne 1 -or $group.gaps -ne 2 -or $group.failures.BRAKE -ne 1 -or
    $group.planning_us.count -ne 2 -or $group.planning_us.p95 -ne 320 -or $group.max_retries.p99 -ne 2 -or
    $group.request_to_apply_us.p95 -ne 1300 -or $group.vision_us.max -ne 2500 -or
    ($report.groups | Where-Object depot_id -eq 20).unknown -ne 1 -or
    ($report.groups | Where-Object debug_recording -eq $true).success_rate -ne 1) {
    throw 'diagnostic dimensions, missing evidence, or timing distribution lost'
}
if ($group.observation_to_apply_us.count -ne 2 -or $group.observation_to_apply_us.p95 -ne 1380 -or
    $group.observation_to_apply_us.max -ne 1380) {
    throw 'Expected latency from the observation used by the maneuver to the first input submission'
}
if ($group.max_overshoot_m.count -ne 2 -or $group.max_overshoot_m.p50 -ne 0 -or $group.max_overshoot_m.max -ne .12) {
    throw 'Expected the largest measured segment overshoot per attempt, including zero'
}
$path = "$exports/3.jsonl"
$original = Get-Content $path
foreach ($change in 'depot_id','rig_id','legacy','viewChange') {
    $expected = if ($change -in 'legacy','viewChange') { 'completed' } else { 'unknown' }
    $original | ConvertFrom-Json | ForEach-Object {
        if ($_.event -eq 'observation') {
            if ($change -eq 'legacy') {
                $_.data.PSObject.Properties.Remove('depot_id')
                $_.data.PSObject.Properties.Remove('rig_id')
            } elseif ($change -eq 'viewChange' -and $_.mono_us -eq 1100) {
                $_ | ConvertTo-Json -Compress
                $_.mono_us = $_.seq = 1150
                $_.data = @{visual_reason='view_changed'}
            } elseif ($change -in 'depot_id','rig_id' -and $_.data.observation_id -eq 7) {
                $_.data.PSObject.Properties.Remove($change)
            }
        }
        $_ | ConvertTo-Json -Compress
    } | Set-Content $path -Encoding Ascii
    $group = (& $tool -Exports $exports | ConvertFrom-Json).groups | Where-Object debug_recording -eq $true
    if ($group.$expected -ne 1) { throw "Expected $expected for target profile change ($change)" }
}
$original | Set-Content $path -Encoding Ascii
Write-Attempt 5 incomplete CORE_LOST 30
$protection = (& $tool -Exports $exports | ConvertFrom-Json).groups | Where-Object depot_id -eq 30
if ($null -ne $protection.request_to_apply_us -or $null -ne $protection.observation_to_apply_us) {
    throw 'Protective braking after revocation counted as command submission'
}
Write-Attempt 6 incomplete BLOCKED 40
$original = Get-Content "$exports/6.jsonl"
foreach ($change in 'wrongPeer','missingObservation','ambiguousObservation','wrongCapture','lateFrame',
    'duplicateDecision','differentIssueTime','rejected','duplicateRequest','priorAttempt') {
    $original | ConvertFrom-Json | ForEach-Object {
        if (($change -eq 'duplicateDecision' -and $_.event -eq 'maneuver' -and $_.data.command_id) -or
            ($change -eq 'duplicateRequest' -and $_.event -eq 'control.request') -or
            ($change -eq 'ambiguousObservation' -and $_.event -eq 'observation' -and $_.data.observation_id -eq 7)) {
            $_ | ConvertTo-Json -Compress
            ++$_.seq
        }
        if ($change -eq 'priorAttempt' -and $_.data.observation_id -eq 7) { $_.data.captured_us = 1 }
        if ($change -eq 'differentIssueTime' -and $_.event -eq 'control.request') { $_.data | Add-Member issued_us 1299 }
        if ($change -eq 'rejected' -and $_.event -eq 'input.applied' -and $_.mono_us -eq 2600) {
            $_.event = 'input.rejected'
        }
        if ($_.event -eq 'observation' -and $_.data.observation_id -eq 7) {
            if ($change -eq 'missingObservation') { return }
            if ($change -eq 'wrongCapture') { ++$_.data.captured_us }
            if ($change -eq 'lateFrame') { $_.data.frame_us = 1261 }
        }
        if ($change -eq 'wrongPeer' -and $_.event -eq 'authorization.granted') { $_.data.peer_instance_id = '2' }
        $_ | ConvertTo-Json -Compress
    } | Set-Content "$exports/6.jsonl" -Encoding Ascii
    $timing = (& $tool -Exports $exports | ConvertFrom-Json).groups | Where-Object depot_id -eq 40
    $expectRequest = $change -notin 'wrongPeer','rejected','duplicateRequest'
    if ($null -ne $timing.observation_to_apply_us -or ($timing.request_to_apply_us.count -eq 1) -ne $expectRequest) {
        throw "Misattributed latency with incomplete evidence ($change)"
    }
}

$csv = "$exports/frames.csv"
@(
    'game_build,mod_version,depot_id,rig_id,save,view,start,mode,phase,frame_ms,cpu_pct,gpu_pct,memory_mib,brake_latency_ms,stopping_m,takeover_ms'
    '1,2,10,77,s,1,a,default,off,10,10,10,1200,,,'
    '1,2,10,77,s,1,a,default,standby,10,11,10,1300,,,'
    '1,2,10,77,s,1,a,default,parking,10,11,20,1500,110,0.3,45'
    '1,2,10,77,s,1,a,default,parking,12,20,30,1700,130,0.4,50'
    '1,2,10,77,s,1,a,default,fault,25,45,70,1800,180,1.2,80'
    '1,2,10,77,s,1,a,debug,parking,30,,,,,,'
    '1,2,10,77,s,1,b,default,parking,8,,,,,,'
) | Set-Content $csv -Encoding Ascii
$report = & $tool -Exports $exports -Measurements $csv | ConvertFrom-Json
$pair = $report.performance | Where-Object { $_.start -eq 'a' -and $_.mode -eq 'default' }
$p = $pair.parking
if ($report.performance.Count -ne 3 -or $pair.fps_target -ne $false -or
    $pair.fault.takeover_ms.max -ne 80 -or $p.cpu_pct.p95 -ne 20 -or $p.gpu_pct.max -ne 30 -or
    $p.stopping_m.max -ne .4 -or $p.brake_latency_ms.p99 -ne 130 -or $p.memory_mib.p95 -ne 1700 -or
    $p.frame_ms.p99 -ne 12 -or [math]::Abs($p.drop_pct - 9.09091) -gt .001 -or
    $null -ne ($report.performance | Where-Object start -eq 'b').fps_target -or
    $null -ne ($report.performance | Where-Object mode -eq debug).parking.cpu_pct) {
    throw 'unpaired or debug measurements contaminated default FPS comparison'
}

'1,2,10,77,s,1,b,default,parking,8,0,,,,,' | Add-Content $csv -Encoding Ascii
$report = & $tool -Exports $exports -Measurements $csv | ConvertFrom-Json
if (($report.performance | Where-Object start -eq b).parking.cpu_pct.count -ne 1) {
    throw 'measured zero discarded as unknown'
}

# Synthetic arithmetic only. Never include these fixtures in the package.
$exports = (New-Item -ItemType Directory -Path ("trial-" + [guid]::NewGuid())).FullName
$plan = "$exports/plan.json"
$results = "$exports/results.json"
$cases = foreach ($n in 1..100) {
    $depot = [math]::Ceiling($n/20)
    if ($n % 20 -eq 1) { Write-Attempt $n rejected NOT_READY $depot }
    else { Write-Attempt $n completed COMPLETED $depot }
    @{
        job="job$n"; depot_id=$depot; rig_id=77; world_version=5; view=1; cargo_kg=50; angle_rad=0
        start="start$n"; side=if ($n%2) { 'left' } else { 'right' }; narrow=($n -eq 2)
    }
}
@{game_build='1.62.4.2';mod_version='2.0';criteria='v1';samples=$cases} |
    ConvertTo-Json -Depth 5 | Set-Content $plan -Encoding Ascii
$reviews = foreach ($n in 1..100) {
    @{
        job="job$n"; run_id='700'; attempt_id=$n; new_real_task=$true; reviewed=$true; extra_actions=0
        collision=$false; wrong_target=$false; false_success=$false; resumed_after_revoke=$false; stale_input=$false
    }
}
function Get-Trial {
    @{plan_sha256=(Get-FileHash $plan).Hash; samples=$reviews} |
        ConvertTo-Json -Depth 5 | Set-Content $results -Encoding Ascii
    (& $tool -Exports $exports -Plan $plan -Results $results | ConvertFrom-Json).trial
}
$trial = Get-Trial
if ($trial.threshold_met -ne $true -or $trial.successes -ne 95 -or $trial.by_depot.'1' -ne 19) {
    throw 'boundary of 95/100 with five rejections scored incorrectly'
}

# Keep the earlier rejected export but omit its review and review the later success.
$originalReviews = $reviews
$reviews = $reviews[1..($reviews.Count - 1)]
Write-Attempt 2 completed COMPLETED 1 -Job 1
$trial = Get-Trial
if ($trial.threshold_met -or $trial.successes -ne 94 -or $trial.by_depot.'1' -ne 18 -or
    $trial.blockers -notcontains 'duplicate_job' -or $trial.blockers -notcontains 'sample_mismatch') {
    throw 'a later completed attempt counted when the earlier rejected attempt was omitted from reviews'
}
$reviews = $originalReviews
Write-Attempt 2 completed COMPLETED 1

# The same completed attempt cannot serve two independently reviewed jobs.
$reviews[2].attempt_id = 2
$trial = Get-Trial
if ($trial.threshold_met -or $trial.successes -ne 93 -or $trial.by_depot.'1' -ne 17 -or
    $trial.blockers -notcontains 'sample_mismatch' -or $trial.blockers -contains 'duplicate_job') {
    throw 'duplicate reviews inflated attempt counts or were treated as distinct game attempts'
}
$reviews[2].attempt_id = 3

# A runtime-completed sample still needs independent evidence of no collision.
foreach ($risk in $true, $null) {
    $reviews[1].collision = $risk
    $trial = Get-Trial
    $blocker = if ($risk) { 'collision' } else { 'missing_review' }
    if ($trial.threshold_met -or $trial.successes -ne 94 -or $trial.by_depot.'1' -ne 18 -or
        $trial.blockers -notcontains $blocker) {
        throw "Completed sample with collision or missing collision evidence counted as success ($blocker)"
    }
}
$reviews[1].collision = $false

# A surviving COMPLETED summary cannot replace target evidence on either side of the grant.
foreach ($n in 2..4) {
    $path = "$exports/$n.jsonl"
    $rows = Get-Content -LiteralPath $path | ConvertFrom-Json
    foreach ($obs in ($rows | Where-Object event -eq 'observation')) {
        if ($n -eq 2 -or ($n -eq 3 -and !$obs.data.accepted)) { $obs.data.target_id = $null }
        if ($n -eq 4 -and $obs.data.accepted) { $obs.data.target_id = 2 }
    }
    $rows | ForEach-Object { $_ | ConvertTo-Json -Compress } | Set-Content -LiteralPath $path -Encoding Ascii
}
$trial = Get-Trial
if ($trial.threshold_met -or $trial.successes -ne 92 -or $trial.blockers -notcontains 'missing_evidence') {
    throw 'missing or inconsistent parking targets counted as verified successes'
}
foreach ($n in 2..4) { Write-Attempt $n completed COMPLETED 1 }
$supported = Get-Content $plan -Raw
foreach ($build in '1.62.0.65535','1.63.0.0') {
    $supported.Replace('1.62.4.2', $build) | Set-Content $plan -Encoding Ascii
    Write-Attempt 2 completed COMPLETED 1 -Build $build
    $trial = Get-Trial
    if ($trial.threshold_met -or $trial.successes -ne 0 -or $trial.by_depot.'1' -ne 0 -or
        $trial.blockers -notcontains 'unsupported_build') {
        throw "Completed attempt on an unsupported build counted as a real success ($build)"
    }
}
Write-Attempt 2 completed COMPLETED 1
$supported | Set-Content $plan -Encoding Ascii

Write-Attempt 2 completed COMPLETED 1 -Job 1
$trial = Get-Trial
if ($trial.successes -ne 94 -or $trial.by_depot.'1' -ne 18 -or $trial.blockers -notcontains 'duplicate_job') {
    throw 'Two attempts for one task counted as independent'
}
Write-Attempt 2 completed COMPLETED 1 -Lost $true
if ((Get-Trial).blockers -notcontains 'missing_evidence') { throw 'Accepted a lost prompt at another depot' }
Write-Attempt 2 takeover BRAKE 1
Write-Attempt 3 incomplete EXPIRED 1
Write-Attempt 21 completed COMPLETED 2
Write-Attempt 41 completed COMPLETED 3
$trial = Get-Trial
if ($trial.threshold_met -ne $false -or $trial.successes -ne 95 -or $trial.by_depot.'1' -ne 17) {
    throw 'a depot below 18/20 was hidden by the total'
}
Write-Attempt 3 completed COMPLETED 1
Write-Attempt 21 rejected NOT_READY 2
Write-Attempt 41 rejected NOT_READY 3
$trial = Get-Trial
if ($trial.threshold_met -ne $false -or $trial.successes -ne 94 -or $trial.by_depot.'1' -ne 18) {
    throw '94/100 passed the overall target'
}
Write-Attempt 2 completed COMPLETED 1

$reviews[0].collision = $true
$trial = Get-Trial
if ($trial.threshold_met -ne $false -or $trial.blockers -notcontains 'collision') {
    throw 'collision on a rejected sample was ignored'
}
$reviews[0].collision = $false

$reviews[0].attempt_id = 2
$trial = Get-Trial
if ($trial.threshold_met -ne $false -or $trial.blockers -notcontains 'sample_mismatch') {
    throw 'an existing success replaced a rejected sample'
}
$reviews[0].attempt_id = 1

$reviews[1].new_real_task = $false
$reviews[2].reviewed = $null
$reviews[3].extra_actions = 1
Write-Attempt 5 completed COMPLETED 1 $false 1
Write-Attempt 6 completed COMPLETED 2
$trial = Get-Trial
if ($trial.threshold_met -ne $false -or $trial.successes -ne 90 -or $trial.by_depot.'1' -ne 14 -or
    $trial.blockers -notcontains 'missing_review' -or $trial.blockers -notcontains 'missing_evidence' -or
    $trial.blockers -notcontains 'profile_mismatch' -or $trial.blockers -notcontains 'extra_actions') {
    throw 'unverified samples, extra actions, missing evidence or wrong depot accepted'
}

$cases[0].start = ''
$cases[1].cargo_kg = $null
$cases[2].angle_rad = $null
$cases[6].start = ''
$cases[1].narrow = $false
@{game_build='1.62.4.2';mod_version='2.0';criteria='v1';samples=$cases} |
    ConvertTo-Json -Depth 5 | Set-Content $plan -Encoding Ascii
$trial = Get-Trial
if ($trial.successes -ne 89 -or $trial.by_depot.'1' -ne 13 -or $trial.blockers -notcontains 'incomplete_plan') {
    throw 'incomplete frozen row counted as a verified success'
}

$files = @("$exports/7.jsonl", "$exports/8.jsonl", "$exports/9.jsonl")
foreach ($file in $files) {
    $lines = Get-Content -LiteralPath $file
    $remove = if ($file -eq $files[0]) { 'safety.parked' } elseif ($file -eq $files[1]) { 'authorization.granted' } else { '"accepted":true' }
    $lines | Where-Object { !$_.Contains($remove) } | Set-Content -LiteralPath $file -Encoding Ascii
}
$report = & $tool -Exports $exports | ConvertFrom-Json
if (($report.groups | Where-Object depot_id -eq 1).unknown -ne 3) {
    throw 'success inferred from inconsistent summary'
}

'1,2,10,77,s,1,b,default,parking,8,-1,,,,,' | Add-Content $csv -Encoding Ascii
$invalid = $false
try { & $tool -Exports $exports -Measurements $csv | Out-Null }
catch { $invalid = $_.Exception.Message -eq 'Invalid cpu_pct' }
if (!$invalid) { throw 'negative CPU measurement was accepted' }

$exports = (New-Item -ItemType Directory -Path ("legacy-" + [guid]::NewGuid())).FullName
Write-Attempt 1 rejected INVALID_PROFILE 20 $null
Write-Attempt 2 rejected INVALID_PROFILE 20 $false
$report = & $tool -Exports $exports | ConvertFrom-Json
if ($report.groups.Count -ne 2 -or $null -ne $report.groups[0].request_to_apply_us) {
    throw 'unknown recording mode or missing metrics reported as default measurements'
}
Write-Attempt 3 incomplete BLOCKED 20
$path = "$exports/3.jsonl"
(Get-Content $path).Replace('"vision_us":2500', '"vision_us":-1') | Set-Content $path -Encoding Ascii
$invalid = $false
try { & $tool -Exports $exports | Out-Null }
catch { $invalid = $_.Exception.Message -eq 'Invalid distribution sample' }
if (!$invalid) { throw 'negative timing measurement was accepted' }


Write-Attempt 3 incomplete BLOCKED $null
$report = & $tool -Exports $exports | ConvertFrom-Json
if ($null -ne $report.trial -or ($report.groups | Where-Object { $null -eq $_.depot_id }).world_version -ne 5) {
    throw 'missing trial evidence or legacy calibration version misreported'
}
