param([string]$Bin)
$ErrorActionPreference = 'Stop'
Set-Location $Bin
$checks = & .\host.exe parking_preconditions
if ($LASTEXITCODE -ne 0) { throw 'Preflight diagnostics failed' }
$env:LOCALAPPDATA = Join-Path $Bin $checks
$checkRun = (Get-ChildItem "$env:LOCALAPPDATA\DockPilot\logs" -Directory | Select-Object -First 1).Name
$all = & .\dockpilot-diag.exe export $checkRun | ConvertFrom-Json
$requests = @($all | Where-Object event -eq 'attempt.requested')
$expected = 'MOVING','TRAILER_DISCONNECTED','STALE_TELEMETRY','NO_JOB'
if ($requests.Count -ne $expected.Count) { throw 'Missing rejected attempt' }
foreach ($i in 0..($requests.Count - 1)) {
    $refusal = & .\dockpilot-diag.exe export $checkRun $requests[$i].attempt_id | ConvertFrom-Json
    if ($LASTEXITCODE -or $refusal[-1].result -ne 'rejected' -or $refusal[-1].gaps -or
        $refusal[-1].final_reason -ne $expected[$i] -or $refusal[-1].first_anomaly -ne $expected[$i] -or
        ($refusal | Where-Object { $_.data.authorization_id -or $_.event -eq 'input.applied' })) {
        throw "Incorrect refusal evidence for $($expected[$i])"
    }
}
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
$stops = @($trace | Where-Object { $_.event -eq 'control.request' -and $_.data.stop })
if (!$stops.Count -or ($stops | Where-Object { $_.data.first_acceptance_us -ne $recognized[0].data.captured_us })) {
    throw 'The backend did not retain the first aligned acceptance sample until parking'
}
# 0.10 m margin + 0.35 m braking + 0.15 m/s creep during 120 ms lag and 160 ms command window.
if ($trace | Where-Object { $_.event -in 'maneuver','observation' -and $_.data.target_id -and
        ($_.data.required_m -lt .49199 -or $_.data.safe_half_length_m -gt 16.44001) }) {
    throw 'Clearance must cover the full command window'
}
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

# Keep the real plugin terminal but damage the observation evidence.
$env:LOCALAPPDATA = Join-Path $Bin "$folder\conflict"
$copy = New-Item -ItemType Directory -Path (Join-Path $env:LOCALAPPDATA ("DockPilot\logs\" + $run.Name)) -Force
Get-ChildItem $run.FullName -Filter 'plugin-*.jsonl' | Copy-Item -Destination $copy.FullName
$core = Get-ChildItem $run.FullName -Filter 'core-*.jsonl' | Select-Object -First 1
$lines = Get-Content $core.FullName
$exports = New-Item -ItemType Directory -Path (Join-Path $env:LOCALAPPDATA 'exports')
$tool = Join-Path $PSScriptRoot '../tools/report.ps1'
$raw | Set-Content -LiteralPath "$exports\attempt.jsonl" -Encoding Ascii
if ((& $tool -Exports $exports | ConvertFrom-Json).groups[0].completed -ne 1) {
    throw 'Real completion missing from report'
}
$grant = $trace | Where-Object event -eq 'authorization.granted'
function Test-AttemptResult($change, $expected = 'unknown') {
    $exportLines = & .\dockpilot-diag.exe export $run.Name $id
    $summary = $exportLines[-1] | ConvertFrom-Json
    if ($LASTEXITCODE -or $summary.result -ne $expected -or $summary.unknown_attempts -ne [int]($expected -eq 'unknown')) {
        "diag-$change"
    }
    # A surviving success summary must not override conflicting exported rows.
    $exportLines[-1] = $raw[-1]
    $exportLines | Set-Content -LiteralPath "$exports\attempt.jsonl" -Encoding Ascii
    try {
        if ((& $tool -Exports $exports | ConvertFrom-Json).groups[0].$expected -ne 1) {
            "report-$change"
        }
    } catch { "report-$change threw $($_.Exception.Message)" }
}
$failures = @()
# A single conflicting decision invalidates a completion, even among matching decisions.
foreach ($change in 'target_id','world_version','authorization_id','zeroAuthorization','negativeBay',
    'fractionalWorld','flagBay','legacy','planTarget','planMalformed') {
    $event = if ($change -like 'plan*') { 'plan' } else { 'maneuver' }
    $modified = $false
    $lines | ForEach-Object {
        $row = $_ | ConvertFrom-Json
        if ($modified -or $row.attempt_id -ne $id -or $row.event -ne $event -or
            !$row.data.target_id -or !$row.data.world_version -or !$row.data.authorization_id) { $_; return }
        switch ($change) {
            'legacy' {
                $row.data.PSObject.Properties.Remove('target_id')
                $row.data.world_version = $null
                $row.data.authorization_id = $null
            }
            'zeroAuthorization' { $row.data.authorization_id = 0 }
            'negativeBay' { $row.data.target_id = -1 }
            'fractionalWorld' { $row.data.world_version += .5 }
            'flagBay' { $row.data.target_id = $true }
            'planTarget' { ++$row.data.target_id }
            'planMalformed' { $row.data.world_version = -1 }
            default { ++$row.data.$change }
        }
        $modified = $true
        $row | ConvertTo-Json -Depth 4 -Compress
    } | Set-Content -LiteralPath (Join-Path $copy.FullName $core.Name) -Encoding Ascii
    if (!$modified) { throw "Missing authorized $event with a known target" }
    $expected = if ($change -eq 'legacy') { 'completed' } else { 'unknown' }
    $failures += @(Test-AttemptResult "$event-$change" $expected)
}
# On a view change, a pre-grant observation can have a known job and profile but no bay.
foreach ($change in 'same','job_id','world_version','depot_id','rig_id') {
    $inserted = $false
    $lines | ForEach-Object {
        $row = $_ | ConvertFrom-Json
        if (!$inserted -and $row.attempt_id -eq $id -and $row.event -eq 'observation' -and
            $row.data.target_id -and $row.mono_us -lt $grant.mono_us) {
            $view = $_ | ConvertFrom-Json
            $view.data.target_id = $null
            $view.data.visual_reason = 'view_changed'
            if ($change -ne 'same') { $view.data.$change = 999 }
            $view | ConvertTo-Json -Depth 4 -Compress
            $inserted = $true
        }
        if ($inserted) { ++$row.seq }
        $row | ConvertTo-Json -Depth 4 -Compress
    } | Set-Content -LiteralPath (Join-Path $copy.FullName $core.Name) -Encoding Ascii
    if (!$inserted) { throw 'No pre-grant target observation' }
    $expected = if ($change -eq 'same') { 'completed' } else { 'unknown' }
    $failures += @(Test-AttemptResult "view-$change" $expected)
}
# After grant, only a confirmed requested view may briefly lack the locked bay.
foreach ($change in 'same','same-sample','unrequested','driving','rolling','stale','old-image','detach',
    'job_id','world_version','depot_id','rig_id','target_id','view') {
    $extra = 0
    $lines | ForEach-Object {
        $row = $_ | ConvertFrom-Json
        if (!$extra -and $row.attempt_id -eq $id -and $row.event -eq 'observation' -and $row.data.target_id -and
            !$row.data.accepted -and $row.data.captured_us -gt $grant.mono_us + 3000) {
            $issued = [Math]::Min($row.mono_us - 2000, $row.data.frame_us - 2500)
            if ($change -ne 'unrequested') {
                $hold = $_ | ConvertFrom-Json
                $hold.mono_us -= 2000
                $hold.event = 'control.request'
                $hold.data = @{
                    dropped=0; queue_peak=0; write_failures=0; authorization_id=$id; command_id=1; phase_id=2
                    view=1; requested_view=2; direction=0; target_throttle=0; target_brake=1; stop=$false
                    issued_us=$issued; observation_id=$row.data.observation_id - 2
                }
                $hold | ConvertTo-Json -Depth 4 -Compress
                ++$extra
                if ($change -eq 'driving') {
                    ++$hold.seq
                    $hold.mono_us += 500
                    $hold.data.direction = -1
                    $hold.data.target_throttle = .2
                    $hold.data.target_brake = 0
                    $hold | ConvertTo-Json -Depth 4 -Compress
                    ++$extra
                }
            }
            $view = $_ | ConvertFrom-Json
            $view.seq += $extra
            $view.mono_us -= 1000
            $view.data.target_id = $null
            $view.data.view = 2
            $view.data.speed_mps = if ($change -eq 'rolling') { .1 } else { 0 }
            $view.data.brake = 1
            --$view.data.observation_id
            if ($change -ne 'stale') {
                $view.data.captured_us -= 2000
                $view.data.frame_us -= 2000
            }
            if ($change -eq 'same-sample') {
                $view.data.captured_us -= 1000
                $row.data.captured_us = $view.data.captured_us
            }
            if ($change -eq 'old-image') { $view.data.captured_us = $view.data.frame_us = $issued }
            $view.data.visual_reason = 'no_marker'
            $view.data.world_reason = 'unconfirmed'
            $view.data | Add-Member -NotePropertyName requested_view -NotePropertyValue 2
            if ($change -in 'job_id','world_version','depot_id','rig_id') { $view.data.$change = 999 }
            $view | ConvertTo-Json -Depth 4 -Compress
            $row.data.speed_mps = 0
            $row.data.brake = 1
            if ($change -ne 'view') { $row.data.view = 2 }
            if ($change -eq 'detach') { $row.data.prompt = 'detach' }
            if ($change -eq 'target_id') { $row.data.target_id = 999 }
            ++$extra
        }
        if ($extra) { $row.seq += $extra }
        $row | ConvertTo-Json -Depth 4 -Compress
    } | Set-Content -LiteralPath (Join-Path $copy.FullName $core.Name) -Encoding Ascii
    if (!$extra) { throw 'No granted observation for the requested view transition' }
    $expected = if ($change -in 'same','same-sample') { 'completed' } else { 'unknown' }
    $failures += @(Test-AttemptResult "granted-view-$change" $expected)
}
$motion = @($trace | Where-Object event -eq 'input.motion')
foreach ($change in 'motionTime','shiftedTime','zeroTime','negativeTime','fractionTime','flagTime','sparseTime',
    'issuedBefore','issuedEqual') {
    $modified = 0
    $lines | ForEach-Object {
        $row = $_ | ConvertFrom-Json
        if ($row.attempt_id -ne $id -or $row.event -ne 'control.request' -or
            $null -eq $row.data.first_acceptance_us) { $_; return }
        ++$modified
        switch ($change) {
            'motionTime' { $row.data.first_acceptance_us = $motion[0].data.captured_us }
            'shiftedTime' { if ($modified -eq 2) { ++$row.data.first_acceptance_us } }
            'zeroTime' { $row.data.first_acceptance_us = 0 }
            'negativeTime' { $row.data.first_acceptance_us = -1 }
            'fractionTime' { $row.data.first_acceptance_us += .5 }
            'flagTime' { $row.data.first_acceptance_us = $true }
            'sparseTime' { if ($modified -gt 1) { $row.data.PSObject.Properties.Remove('first_acceptance_us') } }
            'issuedBefore' { if ($modified -eq 2) { $row.data.issued_us = $row.data.first_acceptance_us - 1 } }
            'issuedEqual' { $row.data.issued_us = $row.data.first_acceptance_us }
        }
        $row | ConvertTo-Json -Depth 4 -Compress
    } | Set-Content -LiteralPath (Join-Path $copy.FullName $core.Name) -Encoding Ascii
    if ($modified -lt 2) { throw 'Missing repeated parking requests' }
    $expected = if ($change -in 'sparseTime','issuedEqual') { 'completed' } else { 'unknown' }
    $failures += @(Test-AttemptResult $change $expected)
}
$observationChanges = 'lost','other','missing','job','world','old','skip','deleted','observer',
    'oldFrame','oldSample','futureFrame','blocked','zeroGap','insufficient'
foreach ($change in $observationChanges) {
    $modified = 0
    $lines | ForEach-Object {
        $row = $_ | ConvertFrom-Json
        if ($row.event -eq 'observation' -and $row.attempt_id -eq $id) {
            if ($change -eq 'old' -and $row.mono_us -lt $grant.mono_us) {
                $row.data.accepted = $true
                $row.data.prompt = 'acceptance'
            }
            elseif ($change -eq 'skip' -and $row.data.accepted -and !$row.data.parking_brake) {
                $row.data.prompt = 'skip'
            }
            elseif ($change -notin 'old','skip' -and $row.data.accepted -and $row.data.parking_brake) {
                if ($change -eq 'deleted') { ++$modified; return }
                switch ($change) {
                    'lost' { $row.data.accepted = $false; $row.data.prompt = 'none' }
                    'other' { $row.data.target_id = 2 }
                    'missing' { $row.data.target_id = $null }
                    'job' { $row.data.job_id = 2 }
                    'world' { $row.data.world_version = 1 }
                    'observer' { $row.instance_id = '4321' }
                    'oldFrame' { $row.data.frame_us = $grant.mono_us - 1 }
                    'oldSample' { $row.data.captured_us = $grant.mono_us - 1 }
                    'futureFrame' { $row.data.frame_us = $row.mono_us + 1 }
                    'blocked' { $row.data.world_reason = 'blocked' }
                    'zeroGap' { $row.data.available_m = 0 }
                    'insufficient' { $row.data.available_m = $row.data.required_m }
                }
            } else { $_; return }
            ++$modified
            $row | ConvertTo-Json -Depth 4 -Compress
        } else { $_ }
    } | Set-Content -LiteralPath (Join-Path $copy.FullName $core.Name) -Encoding Ascii
    if (!$modified) { throw "No matching observation for $change" }
    $failures += @(Test-AttemptResult $change)
}

# Keep the core evidence but break the plugin's authorization history.
$lines | Set-Content -LiteralPath (Join-Path $copy.FullName $core.Name) -Encoding Ascii
$plugin = Get-ChildItem $run.FullName -Filter 'plugin-*.jsonl' | Select-Object -First 1
$pluginLines = Get-Content $plugin.FullName
$changes = 'absent','null','different','instance','peer','loss','duplicate','reason','terminal','order',
    'control','controlPeer','hiddenRevocation','sequence','oldPark','oldMotion','gear','missingMotion'
foreach ($change in $changes) {
    $modified = 0
    $pluginLines | ForEach-Object {
        $row = $_ | ConvertFrom-Json
        if ($row.attempt_id -ne $id) { $_; return }
        if ($row.event -eq 'safety.parked' -and $change -in 'absent','null','different','instance','peer','order','oldPark') {
            switch ($change) {
                'absent' { $row.data.PSObject.Properties.Remove('authorization_id') }
                'null' { $row.data.authorization_id = $null }
                'different' { $row.data.authorization_id = $id + 1 }
                'instance' { $row.instance_id = '1234' }
                'peer' { $row.data.peer_instance_id = '1234' }
                'oldPark' { $row.data.captured_us = $grant.mono_us - 1 }
                'order' { $row.event = 'authorization.revoked'; $row.reason_code = 'COMPLETED' }
            }
        } elseif ($row.event -eq 'input.motion' -and $change -eq 'oldMotion') {
            $row.data.captured_us = $grant.mono_us - 1
        } elseif ($row.event -eq 'input.motion' -and $change -eq 'gear') {
            $row.data.gear = 1
        } elseif ($row.event -eq 'input.motion' -and $change -eq 'missingMotion') {
            ++$modified
            return
        } elseif ($row.event -eq 'safety.stopped' -and $change -eq 'loss') {
            $row.event = 'authorization.revoked'
            $row.reason_code = 'CORE_LOST'
        } elseif ($row.event -eq 'safety.stopped' -and $change -eq 'duplicate') {
            $row.event = 'attempt.requested'
        } elseif ($row.event -eq 'safety.stopped' -and $change -eq 'control') {
            $row.data.authorization_id = $id + 1
        } elseif ($row.event -eq 'safety.stopped' -and $change -eq 'controlPeer') {
            $row.data.peer_instance_id = '1234'
        } elseif ($row.event -eq 'safety.stopped' -and $change -eq 'hiddenRevocation') {
            $_
            ++$row.mono_us
            $row.event = 'authorization.revoked'
            $row.reason_code = 'CORE_LOST'
        } elseif ($row.event -eq 'safety.stopped' -and $change -eq 'sequence') {
            $row.seq = $grant.seq
        } elseif ($row.event -eq 'authorization.revoked' -and $change -eq 'reason') {
            $row.reason_code = 'CORE_LOST'
        } elseif ($row.event -eq 'authorization.revoked' -and $change -eq 'order') {
            $row.event = 'safety.parked'
            $row.reason_code = ''
        } elseif ($row.event -eq 'attempt.finished' -and $change -eq 'terminal') {
            $row.data.authorization_id = 0
        } else { $_; return }
        ++$modified
        $row | ConvertTo-Json -Depth 4 -Compress
    } | Set-Content -LiteralPath (Join-Path $copy.FullName $plugin.Name) -Encoding Ascii
    if (!$modified) { throw "No matching event for $change" }
    $failures += @(Test-AttemptResult $change)
}
# A parked rig with a prompt is insufficient when no sample shows actual travel.
foreach ($source in $plugin,$core) {
    Get-Content $source.FullName | ForEach-Object {
        $row = $_ | ConvertFrom-Json
        if ($row.attempt_id -eq $id -and $row.data.speed_mps) {
            $row.data.speed_mps = 0
            $row | ConvertTo-Json -Depth 4 -Compress
        } else { $_ }
    } | Set-Content -LiteralPath (Join-Path $copy.FullName $source.Name) -Encoding Ascii
}
$failures += @(Test-AttemptResult 'stationary')
# Even a sparse trace cannot use the same telemetry sample for driving and parking.
$confirmed = $recognized | Where-Object { $_.data.parking_brake } | Select-Object -First 1
function Write-Recognition {
    @($site | Where-Object { $_.mono_us -lt $grant.mono_us }) + @($confirmed) |
        ForEach-Object { $_ | ConvertTo-Json -Depth 4 -Compress } |
        Set-Content -LiteralPath (Join-Path $copy.FullName $core.Name) -Encoding Ascii
}
Write-Recognition
$steps = $pluginLines | ConvertFrom-Json | Where-Object { $_.attempt_id -eq $id -and
    $_.event -in 'attempt.requested','authorization.granted','input.motion','safety.parked',
        'authorization.revoked','input.cleared','attempt.finished' }
function Write-Motion($Captured, $Logged) {
    $steps | ForEach-Object {
        if ($_.event -eq 'input.motion') {
            $_.data.captured_us = $Captured
            $_.mono_us = $Logged
        }
        $_ | ConvertTo-Json -Depth 4 -Compress
    } | Set-Content -LiteralPath (Join-Path $copy.FullName $plugin.Name) -Encoding Ascii
}
Write-Motion $confirmed.data.captured_us $confirmed.data.captured_us
$failures += @(Test-AttemptResult 'motionAtRest')
# A plugin callback can log a prior sample after the aligned core image is logged.
Write-Motion ($confirmed.data.captured_us - 1) ($confirmed.mono_us + 1)
$failures += @(Test-AttemptResult 'delayedMotion' 'completed')
# Only capture times move across the deadline. All three logs reach the queue later.
$parkingLimitUs = 180000000
$deadline = $id + $parkingLimitUs
foreach ($offset in -1,0,1,10,20,30) {
    $lastSample = $deadline + $offset
    $confirmed.data.captured_us = $lastSample - 20
    $confirmed.data.frame_us = $lastSample - 10
    $confirmed.mono_us = $deadline + 50
    Write-Recognition
    $time = $deadline + 60
    foreach ($step in $steps) {
        if ($step.event -eq 'safety.parked') { $step.data.captured_us = $lastSample }
        if ($step.event -in 'safety.parked','authorization.revoked','input.cleared','attempt.finished') {
            $step.mono_us = ++$time
        }
    }
    Write-Motion ($lastSample - 30) ($deadline + 40)
    if ($offset -lt 0) {
        $failures += @(Test-AttemptResult 'lastMicrosecond' 'completed')
        # A capture already in progress may still carry the finished attempt ID.
        $late = $confirmed | ConvertTo-Json -Depth 4 -Compress | ConvertFrom-Json
        ++$late.seq
        $late.data.captured_us = $deadline + 110
        $late.data.frame_us = $deadline + 130
        $late.mono_us = $deadline + 200
        $late | ConvertTo-Json -Depth 4 -Compress |
            Add-Content -LiteralPath (Join-Path $copy.FullName $core.Name) -Encoding Ascii
        $failures += @(Test-AttemptResult 'postFinishFrame' 'completed')
        $confirmed.data.frame_us = $deadline
        Write-Recognition
        $failures += @(Test-AttemptResult 'frameDeadline')
    } else { $failures += @(Test-AttemptResult "deadline$offset") }
}
if ($failures.Count) { throw "Inconsistent completion evidence accepted ($failures)" }
if ($motion.Count -ne 1 -or $motion[0].data.speed_mps -ge -.02 -or
    $motion[0].data.captured_us -le $grant.mono_us -or $motion[0].data.captured_us -ge $recognized[0].data.captured_us) {
    throw 'Missing first motion feedback in default diagnostics'
}
