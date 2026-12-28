param([string]$Exports, [string]$Measurements, [string]$Plan, [string]$Results)
$ErrorActionPreference = 'Stop'

function Get-Distribution($Values) {
    $sorted = @($Values | Where-Object { $null -ne $_ } | Sort-Object)
    if (!$sorted.Count) { return $null }
    if (!($sorted[0] -ge 0) -or [double]::IsInfinity($sorted[-1])) { throw 'Invalid distribution sample' }
    [ordered]@{
        count = $sorted.Count
        p50 = $sorted[[math]::Ceiling(0.50 * $sorted.Count) - 1]
        p95 = $sorted[[math]::Ceiling(0.95 * $sorted.Count) - 1]
        p99 = $sorted[[math]::Ceiling(0.99 * $sorted.Count) - 1]
        max = $sorted[-1]
    }
}

function Test-CompletionOrder($Events, $Id) {
    $order = 'attempt.requested','authorization.granted','input.motion','safety.parked',
        'authorization.revoked','input.cleared','attempt.finished'
    $steps = @($Events | Where-Object { $_.event -in $order })
    if (($steps.event -join ',') -cne ($order -join ',')) { return $false }
    $plugin = $steps[0].instance_id
    $core = $steps[0].data.peer_instance_id
    if ($plugin -notmatch '^[1-9]\d*$' -or $core -notmatch '^[1-9]\d*$') { return $false }
    foreach ($step in $steps) {
        if ($step.process -ne 'plugin') { return $false }
        if ($step.event -eq 'attempt.requested') {
            if ($step.data.authorization_id) { return $false }
        } elseif ($step.data.authorization_id -ne $Id) { return $false }
        if ($step.event -in 'authorization.revoked','input.cleared','attempt.finished') {
            if ($step.reason_code -cne 'COMPLETED') { return $false }
        } elseif ($step.reason_code) { return $false }
    }
    $previous = $steps[0].mono_us
    $parkingLimitUs = 180000000
    $deadline = $Id + $parkingLimitUs # Start-key timestamp, independent of log delivery.
    $sequence = @{ plugin=0; core=0 }
    foreach ($event in $Events) {
        if ($event.event -eq 'attempt.rejected' -or $event.mono_us -lt $previous -or
            ($event.data.authorization_id -and $event.data.authorization_id -ne $Id)) { return $false }
        if ($event.event -in 'input.motion','safety.parked' -or
            ($event.data.accepted -and $event.mono_us -le $steps[-1].mono_us)) {
            if ($event.data.captured_us -lt $Id -or $event.data.captured_us -ge $deadline -or
                $event.data.frame_us -ge $deadline) { return $false }
        }
        if ($event.process -eq 'core') {
            if ($event.instance_id -ne $core) { return $false }
        } elseif ($event.process -ne 'plugin' -or $event.event -eq 'observation' -or
            $event.instance_id -ne $plugin -or $event.data.peer_instance_id -ne $core) { return $false }
        if ($event.seq -le $sequence[$event.process]) { return $false }
        $sequence[$event.process] = $event.seq
        $previous = $event.mono_us
    }
    return $true
}

function Get-InputTimings($Events, $Observations, $Request) {
    $core = $Request.data.peer_instance_id
    if ($core -notmatch '^[1-9]\d*$' -or $Request.instance_id -notmatch '^[1-9]\d*$') { return }
    # The vision thread may log the observation after handing it to the controller.
    # Keep null entries for duplicate IDs so a later row cannot resolve an ambiguous match.
    $samples = @{}
    foreach ($obs in $Observations) {
        $id = $obs.data.observation_id
        if ($obs.instance_id -ne $core -or !$id) { continue }
        $samples[$id] = if (!$samples.ContainsKey($id)) { $obs.data }
    }
    $decisions = @{}
    $commands = @{}
    $authorized = $false
    foreach ($event in $Events) {
        $data = $event.data
        if ($event.process -eq 'plugin') {
            if ($event.instance_id -ne $Request.instance_id) { continue }
            if ($event.event -in 'authorization.revoked','input.cleared','attempt.finished') { break }
            if ($event.event -eq 'authorization.granted') {
                $authorized = $data.authorization_id -eq $Request.attempt_id -and $data.peer_instance_id -eq $core
            }
        }
        if (!$authorized -or !$data.command_id -or $data.authorization_id -ne $Request.attempt_id) { continue }
        $key = $data.command_id
        if ($event.process -eq 'core' -and $event.instance_id -eq $core) {
            if ($event.event -eq 'maneuver' -and $data.observation_id) {
                $decisions[$key] = if (!$decisions.ContainsKey($key)) { $data }
            } elseif ($event.event -eq 'control.request') {
                $commands[$key] = if (!$commands.ContainsKey($key)) { $event }
            }
        } elseif ($event.process -eq 'plugin' -and $data.peer_instance_id -eq $core -and
                  $event.event -in 'input.applied','input.rejected') {
            $control = $commands[$key]
            $commands[$key] = $null
            if (!$control -or $event.event -eq 'input.rejected') { continue }
            $decision = $decisions[$key]
            $sample = if ($decision) { $samples[$decision.observation_id] }
            [pscustomobject]@{
                request_to_apply_us = $event.mono_us - $control.mono_us
                observation_to_apply_us = if ($decision -and $sample.captured_us -ge $Request.attempt_id -and
                    $sample.captured_us -eq $decision.captured_us -and $sample.frame_us -ge $sample.captured_us -and
                    $sample.frame_us -le $decision.issued_us -and $decision.issued_us -le $control.mono_us -and
                    ($null -eq $control.data.issued_us -or $control.data.issued_us -eq $decision.issued_us)) {
                    $event.mono_us - $sample.captured_us
                }
            }
        }
    }
}

function Read-Attempt($File) {
    $rows = @(Get-Content -LiteralPath $File -Encoding UTF8 | ConvertFrom-Json)
    $summary = $rows[-1]
    $events = @($rows | Where-Object attempt_id)
    $id = $events[0].attempt_id
    if (!$id -or $summary.event -ne 'summary' -or $summary.result -notin
        'completed','rejected','takeover','incomplete','unknown' -or
        ($rows | Where-Object { $_.schema_version -ne 1 -or $_.run_id -ne $summary.run_id }) -or
        ($events | Where-Object attempt_id -ne $id)) {
        throw 'Expected one dockpilot-diag export RUN ATTEMPT per JSONL file'
    }
    $plugin = $events | Where-Object process -eq 'plugin'
    $request = $plugin | Where-Object event -eq 'attempt.requested' | Select-Object -First 1
    $finish = $plugin | Where-Object event -eq 'attempt.finished' | Select-Object -First 1
    $observations = $events | Where-Object { $_.event -eq 'observation' -and $_.process -eq 'core' }
    $maneuvers = $events | Where-Object { $_.event -in 'plan','recovery','maneuver' }
    # Preserve unknown outcomes, even if a summary survives a damaged export.
    $complete = $summary.result -eq 'completed'
    $valid = $null -ne $request -and $null -ne $finish -and $finish.mono_us -ge $request.mono_us -and
        $finish.reason_code -eq $summary.final_reason
    if ($complete) { $valid = $valid -and (Test-CompletionOrder $events $id) }
    if ($valid -and $complete) {
        $lifetimeUs = 160000
        $grant = $plugin | Where-Object event -eq 'authorization.granted'
        $motion = $plugin | Where-Object event -eq 'input.motion'
        $travel = $motion.data
        $valid = $travel.command_id -gt 0 -and $travel.connected -eq $true -and
            $travel.parking_brake -eq $false -and [math]::Abs($travel.speed_mps) -gt .02 -and
            [math]::Abs($travel.speed_mps) -le (5 / 3.6) -and $travel.speed_mps * $travel.gear -gt 0 -and
            $travel.captured_us -gt $grant.mono_us -and $travel.captured_us -le $motion.mono_us -and
            $motion.mono_us - $travel.captured_us -lt $lifetimeUs
        $accepted = $observations | Where-Object {
            $_.data.accepted -eq $true -and $_.mono_us -ge $grant.mono_us
        } | Select-Object -First 1
        $parked = $plugin | Where-Object {
            $_.event -eq 'safety.parked' -and $_.data.connected -eq $true -and $_.data.parking_brake -eq $true -and
            $null -ne $_.data.speed_mps -and [math]::Abs($_.data.speed_mps) -le .02 -and
            $_.mono_us -ge $accepted.mono_us -and $_.mono_us -le $finish.mono_us
        }
        $valid = $valid -and $accepted -and $parked -and $summary.final_reason -eq 'COMPLETED' -and
            $plugin.event -notcontains 'takeover.player'
        $targetBeforeGrant = $false
        $recognizedParked = $false
        $firstAcceptance = $accepted.data.captured_us
        $missingBay = $null
        $switchingPhase = 2
        $viewTimeoutUs = 3000000
        $viewRequest = $events | Where-Object {
            $_.event -eq 'control.request' -and $_.process -eq 'core' -and $_.mono_us -ge $grant.mono_us -and
            $_.data.authorization_id -eq $id -and $_.data.command_id -gt 0 -and
            $_.data.phase_id -eq $switchingPhase -and $_.data.observation_id -gt 0 -and
            $_.data.issued_us -gt 0 -and $_.data.issued_us -le $_.mono_us -and
            $_.data.view -in 1,2 -and $_.data.requested_view -in 1,2 -and $_.data.view -ne $_.data.requested_view -and
            $_.data.stop -eq $false -and $_.data.direction -eq 0 -and
            $_.data.target_throttle -eq 0 -and $_.data.target_brake -eq 1
        } | Select-Object -First 1
        $viewConfirmedAt = 0
        foreach ($obs in $observations) {
            if (!$valid -or $obs.mono_us -gt $finish.mono_us) { continue }
            if ($obs.data.accepted -and $obs.data.captured_us -lt $firstAcceptance) {
                $firstAcceptance = $obs.data.captured_us
            }
            if (($obs.data.accepted -eq $true) -ne ($obs.data.prompt -eq 'acceptance')) { $valid = $false }
            if ($obs.data.accepted -and ($obs.data.captured_us -le $travel.captured_us -or
                $obs.data.frame_us -lt $obs.data.captured_us -or $obs.data.frame_us -gt $obs.mono_us -or
                $obs.mono_us - $obs.data.captured_us -ge $lifetimeUs -or $obs.data.world_reason -cne 'clear' -or
                $obs.data.required_m -le 0 -or $obs.data.available_m -le $obs.data.required_m)) { $valid = $false }
            if ($obs.mono_us -ge $accepted.mono_us -and !$obs.data.accepted) { $valid = $false }
            if ($obs.mono_us -le $parked.mono_us) {
                $recognizedParked = $obs.data.accepted -eq $true -and $obs.data.parking_brake -eq $true -and
                    $obs.data.connected -eq $true -and $null -ne $obs.data.speed_mps -and
                    [math]::Abs($obs.data.speed_mps) -le .02 -and
                    $parked.data.captured_us -ge $obs.data.captured_us -and
                    $parked.data.captured_us -le $parked.mono_us -and
                    $parked.mono_us - $obs.data.captured_us -lt $lifetimeUs
            }
            $beforeGrant = $obs.mono_us -lt $grant.mono_us
            $synchronized = $obs.data.captured_us -gt 0 -and $obs.data.frame_us -ge $obs.data.captured_us -and
                $obs.data.frame_us -le $obs.mono_us -and $obs.mono_us - $obs.data.captured_us -lt $lifetimeUs
            $held = $synchronized -and $obs.data.observation_id -gt 0 -and $obs.data.connected -eq $true -and
                $obs.data.paused -eq $false -and $obs.data.prompt -eq 'none' -and $null -ne $obs.data.speed_mps -and
                [math]::Abs($obs.data.speed_mps) -le .02 -and $obs.data.brake -ge .95 -and $obs.data.brake -le 1
            $viewInTime = $viewRequest -and !$viewConfirmedAt -and $obs.mono_us -ge $viewRequest.mono_us -and
                $obs.mono_us - $viewRequest.data.issued_us -lt $viewTimeoutUs -and
                $obs.data.frame_us -gt $viewRequest.data.issued_us -and
                $obs.data.observation_id -gt $viewRequest.data.observation_id -and
                $obs.data.view -eq $viewRequest.data.requested_view
            $requestedView = $viewInTime -and !$obs.data.target_id -and $held -and
                $obs.data.view -eq $obs.data.requested_view -and
                !$obs.data.accepted -and $obs.data.prompt -eq 'none' -and $obs.data.world_reason -eq 'unconfirmed' -and
                $obs.data.visual_reason -in 'view_changed','no_marker'
            if ($requestedView) {
                if ($missingBay -and ($obs.data.captured_us -lt $missingBay.data.captured_us -or
                    $obs.data.frame_us -le $missingBay.data.frame_us -or
                    $obs.data.observation_id -le $missingBay.data.observation_id)) {
                    $valid = $false
                }
                $missingBay = $obs
            } elseif ($missingBay) {
                if (!$viewInTime -or !$held -or $obs.data.accepted -or
                    $obs.data.captured_us -lt $missingBay.data.captured_us -or $obs.data.frame_us -le $missingBay.data.frame_us -or
                    $obs.data.observation_id -le $missingBay.data.observation_id) { $valid = $false }
                $viewConfirmedAt = $obs.mono_us
                $missingBay = $null
            } elseif ($viewInTime -and $held -and $obs.data.target_id -eq $accepted.data.target_id -and !$obs.data.accepted) {
                $viewConfirmedAt = $obs.mono_us
            }
            $switching = !$obs.data.target_id -and ($beforeGrant -or $requestedView)
            if (!$switching) {
                foreach ($key in 'job_id','target_id','world_version') {
                    if ($obs.data.$key -notmatch '^[1-9]\d*$') { $valid = $false }
                }
                if ($obs.mono_us -lt $grant.mono_us) { $targetBeforeGrant = $true }
            }
            foreach ($key in 'job_id','target_id','world_version','depot_id','rig_id') {
                if (!$obs.data.$key -and (($beforeGrant -and $switching) -or
                    ($requestedView -and $key -eq 'target_id') -or !$accepted.data.$key)) { continue }
                if ($obs.data.$key -ne $accepted.data.$key) { $valid = $false }
            }
        }
        foreach ($decision in $maneuvers) {
            if ($decision.data.invalid_maneuver_identity) { $valid = $false }
            foreach ($key in 'authorization_id','target_id','world_version') {
                $value = $decision.data.$key
                $expected = if ($key -eq 'authorization_id') { $id } else { $accepted.data.$key }
                if ($null -ne $value -and ($value -is [bool] -or $value -is [string] -or $value -ne $expected)) {
                    $valid = $false
                }
            }
        }
        foreach ($control in $events) {
            if ($control.event -ne 'control.request') { continue }
            if ($viewRequest -and $control.process -eq 'core' -and $control.mono_us -ge $viewRequest.mono_us -and
                $control.mono_us -lt $viewConfirmedAt -and
                ($control.data.direction -ne 0 -or $control.data.target_throttle -ne 0 -or $control.data.target_brake -ne 1)) {
                $valid = $false
            }
            $reported = $control.data.first_acceptance_us
            if ($control.data.invalid_first_acceptance -or ($null -ne $reported -and
                ($reported -is [bool] -or $reported -is [string] -or $reported -ne $firstAcceptance -or
                 ($null -ne $control.data.issued_us -and $reported -gt $control.data.issued_us)))) {
                $valid = $false
            }
        }
        $valid = $valid -and $targetBeforeGrant -and $recognizedParked -and (!$viewRequest -or $viewConfirmedAt)
    }
    $profile = $observations | Where-Object { $_.data.world_version -or $_.data.depot_id } | Select-Object -First 1
    $job = $request.data.job_id
    if (!$job) { $job = $observations.data.job_id | Where-Object { $_ } | Select-Object -First 1 }
    if ($complete -and $job -ne $accepted.data.job_id) { $valid = $false }
    $plans = @($maneuvers | Where-Object { $_.data.plan_id } |
        Group-Object { $_.data.plan_id } | ForEach-Object { $_.Group[0].data.planning_us })
    $timings = Get-InputTimings $events $observations $request
    [pscustomobject]@{
        key = "$($summary.run_id)/$id"
        task = if ($job -and $request.instance_id) { "$($summary.run_id)/$($request.instance_id)/$job" } else { $null }
        game_build = $request.game_build
        mod_version = $events[0].mod_version
        debug_recording = $request.data.debug_recording
        depot_id = $profile.data.depot_id
        rig_id = $profile.data.rig_id
        world_version = $profile.data.world_version
        requested = $plugin.event -contains 'takeover.requested'
        taken = $plugin.event -contains 'takeover.player'
        planning_us = $plans
        replans = if ($plans.Count) { $plans.Count - 1 } else { $null }
        max_retries = ($maneuvers.data | Measure-Object retries -Maximum).Maximum
        max_overshoot_m = ($maneuvers.data.overshoot_m | Measure-Object -Maximum).Maximum
        vision_us = $observations.data.vision_us
        request_to_apply_us = $timings.request_to_apply_us
        observation_to_apply_us = $timings.observation_to_apply_us
        result = if ($valid) { $summary.result } else { 'unknown' }
        reason = $(if ($valid) { $summary.final_reason })
        gaps = $summary.gaps
        duration_ms = if ($valid) { ($finish.mono_us - $request.mono_us) / 1000 }
    }
}

function Get-Summary($Attempts) {
    $first = $Attempts[0]
    $failures = @{}
    foreach ($attempt in $Attempts) {
        if ($attempt.result -ne 'completed') {
            $code = if ($attempt.reason) { $attempt.reason } else { 'UNKNOWN' }
            $failures[$code]++
        }
    }
    $taken = @($Attempts | Where-Object taken).Count
    $completed = @($Attempts | Where-Object result -eq 'completed').Count
    $rejected = @($Attempts | Where-Object result -eq 'rejected').Count
    [ordered]@{
        game_build = $first.game_build
        mod_version = $first.mod_version
        attempts = $Attempts.Count
        depot_id = $first.depot_id
        rig_id = $first.rig_id
        world_version = $first.world_version
        debug_recording = $first.debug_recording
        completed = $completed
        success_rate = $completed / $Attempts.Count
        rejected = $rejected
        rejection_rate = $rejected / $Attempts.Count
        unknown = @($Attempts | Where-Object result -eq 'unknown').Count
        player_takeovers = $taken
        takeover_rate = $taken / $Attempts.Count
        takeover_requests = @($Attempts | Where-Object requested).Count
        timeouts = @($Attempts | Where-Object reason -match '(_TIMEOUT|^EXPIRED)$').Count
        planning_us = Get-Distribution $Attempts.planning_us
        replans = Get-Distribution $Attempts.replans
        max_retries = Get-Distribution $Attempts.max_retries
        max_overshoot_m = Get-Distribution $Attempts.max_overshoot_m
        vision_us = Get-Distribution $Attempts.vision_us
        request_to_apply_us = Get-Distribution $Attempts.request_to_apply_us
        observation_to_apply_us = Get-Distribution $Attempts.observation_to_apply_us
        failures = $failures
        gaps = ($Attempts | Measure-Object gaps -Sum).Sum
        duration_ms = Get-Distribution $Attempts.duration_ms
    }
}

function Get-Performance($Path) {
    $keys = 'game_build','mod_version','depot_id','rig_id','save','view','start','mode'
    $metrics = 'frame_ms','cpu_pct','gpu_pct','memory_mib','brake_latency_ms','stopping_m','takeover_ms'
    $rows = Import-Csv -LiteralPath $Path -Encoding UTF8
    foreach ($row in $rows) {
        foreach ($key in $keys) {
            if ($row.$key -notmatch '^[A-Za-z0-9._-]{1,64}$') { throw "Missing or invalid $key" }
        }
        if ($row.phase -notin 'off','standby','parking','fault' -or $row.mode -notin 'default','debug') {
            throw 'Invalid phase or mode'
        }
        foreach ($metric in $metrics) {
            if (!$row.$metric) { continue }
            $value = [double]$row.$metric
            if (!($value -ge 0) -or [double]::IsInfinity($value) -or ($metric -like '*_pct' -and $value -gt 100)) {
                throw "Invalid $metric"
            }
            $row.$metric = $value
        }
        if (!($row.frame_ms -gt 0)) { throw 'Expected positive frame_ms' }
    }
    foreach ($group in ($rows | Group-Object -Property $keys -CaseSensitive)) {
        $comparison = [ordered]@{}
        foreach ($key in $keys) { $comparison[$key] = $group.Group[0].$key }
        foreach ($phase in 'off','standby','parking','fault') {
            $frames = @($group.Group | Where-Object phase -eq $phase)
            if (!$frames.Count) { continue }
            $fps = 1000 / ($frames | Measure-Object frame_ms -Average).Average
            $stats = [ordered]@{ fps = $fps }
            if ($comparison.off) { $stats.drop_pct = 100 * (1 - $fps / $comparison.off.fps) }
            foreach ($metric in $metrics) {
                $stats[$metric] = Get-Distribution ($frames | ForEach-Object {
                    if ($_.$metric -is [double]) { $_.$metric }
                })
            }
            $comparison[$phase] = $stats
        }
        $comparison.fps_target = if ($comparison.mode -eq 'default' -and $comparison.off -and
            $comparison.standby -and $comparison.parking) {
            $minimum = $comparison.off.fps * 0.95
            $comparison.standby.fps -ge $minimum -and $comparison.parking.fps -ge $minimum
        }
        $comparison
    }
}

function Get-Trial($Plan, $Results, $Attempts) {
    $frozen = Get-Content -LiteralPath $Plan -Encoding UTF8 -Raw | ConvertFrom-Json
    $reviews = Get-Content -LiteralPath $Results -Encoding UTF8 -Raw | ConvertFrom-Json
    if ($reviews.plan_sha256 -ne (Get-FileHash -LiteralPath $Plan).Hash) { throw 'Plan hash mismatch' }
    $blockers = @()
    $supportedBuild = $frozen.game_build -match '^1\.62\.\d+\.\d+$' -and $frozen.game_build -ne '1.62.0.65535'
    if (!$supportedBuild) { $blockers += 'unsupported_build' }
    $jobs = @{}
    $attemptCounts = @{}
    $taskCounts = @{}
    foreach ($attempt in $Attempts.Values) {
        $task = $attempt.task
        if (!$task) { continue }
        if ($taskCounts[$task]) { $blockers += 'duplicate_job' }
        $taskCounts[$task]++
    }
    foreach ($review in $reviews.samples) {
        $key = "$($review.run_id)/$($review.attempt_id)"
        $duplicateReview = $review.job -and $jobs.ContainsKey($review.job)
        if (!$review.job -or $duplicateReview -or $attemptCounts[$key] -or !$Attempts[$key]) {
            $blockers += 'sample_mismatch'
        }
        $verified = $review.new_real_task -is [bool] -and $review.new_real_task -and
            $review.reviewed -is [bool] -and $review.reviewed
        if (!$verified) { $blockers += 'missing_review' }
        $attemptCounts[$key]++
        foreach ($risk in 'collision','wrong_target','false_success','resumed_after_revoke','stale_input') {
            $value = $review.$risk
            if ($value -is [bool] -and !$value) { continue }
            $verified = $false
            $blockers += if ($value -is [bool]) { $risk } else { 'missing_review' }
        }
        if ($review.job) {
            $jobs[$review.job] = if (!$duplicateReview) { @{ sample = $review; verified = $verified } }
        }
    }
    $depots = @($frozen.samples | Group-Object depot_id)
    if ($frozen.samples.Count -ne 100 -or $reviews.samples.Count -ne 100 -or $Attempts.Count -ne 100 -or
        $depots.Count -ne 5 -or ($depots | Where-Object Count -ne 20)) {
        $blockers += 'sample_mismatch'
    }
    if (!$frozen.criteria -or !$frozen.game_build -or !$frozen.mod_version -or
        $frozen.samples.side -notcontains 'left' -or $frozen.samples.side -notcontains 'right' -or
        $frozen.samples.narrow -notcontains $true) { $blockers += 'incomplete_plan' }
    $successes = 0
    $byDepot = @{}
    foreach ($case in $frozen.samples) {
        $incompleteCase = !$case.job -or !$case.start -or !$case.view -or $case.side -notin 'left','right' -or
            $case.narrow -isnot [bool] -or $case.depot_id -notmatch '^[1-9]\d*$' -or
            $case.rig_id -notmatch '^[1-9]\d*$' -or $case.world_version -notmatch '^[1-9]\d*$' -or
            $case.cargo_kg -notmatch '^\d+(\.\d+)?$' -or $case.angle_rad -notmatch '^-?\d+(\.\d+)?$'
        if ($incompleteCase) { $blockers += 'incomplete_plan' }
        $reviewEntry = if ($case.job) { $jobs[$case.job] }
        if (!$reviewEntry) { $blockers += 'sample_mismatch'; continue }
        $jobs.Remove($case.job)
        $review = $reviewEntry.sample
        $key = "$($review.run_id)/$($review.attempt_id)"
        $attempt = $Attempts[$key]
        $depot = [string]$case.depot_id
        if (!$byDepot.ContainsKey($depot)) { $byDepot[$depot] = 0 }
        $missingEvidence = $attempt.result -eq 'unknown' -or $attempt.gaps -ne 0 -or $null -eq $attempt.duration_ms -or
            $attempt.debug_recording -isnot [bool] -or $attempt.debug_recording
        if ($attempt.result -eq 'completed' -and (!$attempt.depot_id -or !$attempt.rig_id -or !$attempt.world_version)) {
            $missingEvidence = $true
        }
        if ($missingEvidence) { $blockers += 'missing_evidence' }
        $profileMismatch = $attempt.game_build -ne $frozen.game_build -or $attempt.mod_version -ne $frozen.mod_version -or
            ($attempt.depot_id -and $attempt.depot_id -ne $case.depot_id) -or
            ($attempt.rig_id -and $attempt.rig_id -ne $case.rig_id) -or
            ($attempt.world_version -and $attempt.world_version -ne $case.world_version)
        if ($profileMismatch) { $blockers += 'profile_mismatch' }
        if ($attempt.result -eq 'completed') {
            if ($review.extra_actions -isnot [int] -and $review.extra_actions -isnot [long] -or $review.extra_actions -ne 0) {
                $blockers += 'extra_actions'
                continue
            }
            if (!$supportedBuild -or $incompleteCase -or !$reviewEntry.verified -or $missingEvidence -or $profileMismatch -or
                $attemptCounts[$key] -ne 1 -or !$attempt.task -or $taskCounts[$attempt.task] -ne 1) { continue }
            $byDepot[$depot]++
            $successes++
        }
    }
    [ordered]@{
        successes = $successes
        by_depot = $byDepot
        blockers = @($blockers | Sort-Object -Unique)
        threshold_met = !$blockers -and $successes -ge 95 -and $byDepot.Count -eq 5 -and
            ($byDepot.Values | Measure-Object -Minimum).Minimum -ge 18
    }
}

$attempts = @{}
$hashes = @{}
foreach ($file in (Get-ChildItem -LiteralPath $Exports -File -Filter '*.jsonl')) {
    $hash = (Get-FileHash -LiteralPath $file.FullName).Hash
    if ($hashes[$hash]) { continue }
    $hashes[$hash] = $true
    $attempt = Read-Attempt $file.FullName
    if ($attempts[$attempt.key]) { throw 'Conflicting exports for the same attempt' }
    $attempts[$attempt.key] = $attempt
}
$groups = $attempts.Values | Group-Object game_build,mod_version,depot_id,rig_id,world_version,debug_recording
[ordered]@{
    trial = if ($Plan -or $Results) { Get-Trial $Plan $Results $attempts } else { $null }
    performance = @(if ($Measurements) { Get-Performance $Measurements })
    groups = @(foreach ($group in $groups) { Get-Summary $group.Group })
} | ConvertTo-Json -Depth 8
