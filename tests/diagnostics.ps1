param([string]$Bin)
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $Bin
$env:LOCALAPPDATA = Join-Path $Bin ("diag-" + [guid]::NewGuid())
$folder = Join-Path $env:LOCALAPPDATA 'DockPilot\logs\123'
New-Item -ItemType Directory -Path $folder | Out-Null

# Feed the actual slow-disk writer output through the sanitized per-attempt export.
$backlog = Join-Path $folder 'plugin-456-0.jsonl'
& .\log_test.exe backlog | Set-Content -LiteralPath $backlog -Encoding Ascii
if ($LASTEXITCODE) { throw 'Slow disk exercise failed' }
$saved = & .\dockpilot-diag.exe export 123 42 | ConvertFrom-Json
if ($LASTEXITCODE -or $saved[-1].gaps -lt 1 -or $saved[-1].result -ne 'incomplete' -or
    $saved[-1].first_anomaly -ne 'RECORDING_BACKLOG' -or $saved[-1].final_reason -ne 'CORE_LOST' -or
    @($saved | Where-Object event -eq 'attempt.finished').Count -ne 1 -or
    @($saved | Where-Object { $_.data.target_brake -eq 1 -and !$_.data.park }).Count -ne 1 -or
    @($saved | Where-Object { $_.data.down }).Count -ne 1 -or !($saved.data.park -contains $true)) {
    throw 'Lost fault, control transition or terminal evidence under pressure'
}

function New-Event([string]$Source, [int]$Sequence, [int]$Time, [string]$Event, [int]$Attempt) {
    @{
        schema_version=1; run_id='123'; process=$Source; instance_id='456'; seq=$Sequence
        utc='2026-01-01T00:00:00.000Z'; mono_us=$Time; event=$Event; attempt_id=$Attempt
        reason_code='M1_DISABLED'; data=@{dropped=0;write_failures=0;queue_peak=3;path='PRIVATE'}
        screenshot='PRIVATE'; player='PRIVATE'
    } | ConvertTo-Json -Compress
}

$plugin = Join-Path $folder 'plugin-456-0.jsonl'
$core = Join-Path $folder 'core-456-0.jsonl'
$owner = New-Event core 1 20 trial.recording 42 | ConvertFrom-Json
$owner | Add-Member -NotePropertyMembers @{recording_id=9}
$owner.data | Add-Member -NotePropertyMembers @{batch_id=7;test_id=1}
$owner | ConvertTo-Json -Compress | Set-Content $core -Encoding Ascii
$protected = New-Event plugin 2 30 input.applied 42 | ConvertFrom-Json
$protected | Add-Member -NotePropertyMembers @{sim_time=30}
$protected.data | Add-Member -NotePropertyMembers @{authorization_id=42;command_id=$null;target_steering=.1}
@(
    New-Event plugin 1 10 attempt.requested 42
    $protected | ConvertTo-Json -Compress
    New-Event plugin 3 40 attempt.finished 42
) | Set-Content $plugin -Encoding Ascii
$incomplete = & "$PSScriptRoot/../tools/trial-report.ps1" -Bin $Bin -Run 123 -Batch 7 | ConvertFrom-Json
if ($incomplete.runs[0].gaps -or $incomplete.runs[0].steering_response.Count -or
    $incomplete.pending[0].recording -ne 9) { throw 'A protective correction has no steering command' }
@(
    New-Event plugin 1 10 attempt.requested 42
    New-Event plugin 3 30 attempt.finished 42
    New-Event plugin 3 30 attempt.finished 42
    New-Event plugin 4 40 attempt.requested 43
    '{"truncated":'
) | Set-Content -LiteralPath $plugin -Encoding Ascii
New-Event core 1 20 attempt.rejected 42 | Set-Content -LiteralPath $core -Encoding Ascii

$raw = & .\dockpilot-diag.exe export 123 42
if ($LASTEXITCODE -ne 0) { throw "export failed" }
if ($raw -match 'PRIVATE|truncated') { throw "private data leaked" }
$rows = @($raw | ForEach-Object { $_ | ConvertFrom-Json })
if ($rows.Count -ne 4 -or ($rows[0..2].event -join ',') -ne 'attempt.requested,attempt.rejected,attempt.finished') {
    throw "wrong order, duplicate or unrelated attempt"
}
if ($rows[3].gaps -ne 2 -or $rows[3].result -ne 'rejected' -or $rows[3].schema_version -ne 1) {
    throw "missing gap or outcome"
}

$all = & .\dockpilot-diag.exe export 123 | ConvertFrom-Json
if ($all[-1].unknown_attempts -ne 1 -or $all[-1].gaps -lt 3) {
    throw 'interrupted attempt must be unknown in the run summary'
}
$unknown = & .\dockpilot-diag.exe export 123 43 | ConvertFrom-Json
if ($unknown[-1].result -ne 'unknown') { throw 'inferred outcome after interruption' }

$env:DOCKPILOT_TEST_HISTORY = $env:LOCALAPPDATA
& .\host.exe recover
if ($LASTEXITCODE -ne 0) { throw 'restart failed' }
$history = & .\dockpilot-diag.exe export 123 43 | ConvertFrom-Json
if ($history[-1].result -ne 'unknown' -or !($history.event -contains 'attempt.interrupted')) {
    throw 'next startup did not flag the interrupted attempt'
}

$observation = New-Event core 2 50 observation 0 | ConvertFrom-Json
$observation | Add-Member -NotePropertyMembers @{ sim_time=10; recording_id=$null }
$observation.data | Add-Member -NotePropertyMembers @{
    visual_reason='no_marker'; prompt='none'; accepted=$false
    arc_status='partial'; arc_reason='incomplete_geometry'; arc_candidates=1
    visible_arcs=@(@{px=@(1209,561);color='green';score=0.8;path='PRIVATE'})
}
$observation | ConvertTo-Json -Depth 6 -Compress | Add-Content -LiteralPath $core -Encoding Ascii
$exported = & .\dockpilot-diag.exe export 123
$arc = ($exported | ConvertFrom-Json | Where-Object event -eq 'observation').data.visible_arcs[0]
if ($LASTEXITCODE -or $exported -match 'PRIVATE' -or $arc.color -ne 'green' -or
    $arc.score -ne 0.8 -or ($arc.px -join ',') -ne '1209,561') { throw 'Lost or unsanitized arc evidence' }

$review = New-Event core 3 60 astra.review 44 | ConvertFrom-Json
$review.reason_code = ''
$review.data | Add-Member -NotePropertyMembers @{
    astra_round=1; request_observation=10; target_id=2; view=1; verified_corners=6; astra_us=2400
    model='gpt-6.3-astra'; input_tokens=24; output_tokens=25; plan_kind=0; action_count=1; image='PRIVATE'
    actions=@(@{direction=-1; trailer_x_m=2; trailer_y_m=3; trailer_rad=0.1; articulation_rad=-0.2; reason='PRIVATE'})
}
$route = New-Event core 4 61 astra.route 44 | ConvertFrom-Json
$route.reason_code = 'PLAN_UNSAFE'
$route.data | Add-Member -NotePropertyMembers @{
    astra_round=1; request_observation=10; observation_id=11; route_check='validate'
    target_id=2; failed_action=1; available_m=0.4; required_m=0.8; adopted=$false; reason='PRIVATE'
}
$stop = New-Event core 5 62 astra.route 44 | ConvertFrom-Json
$stop.reason_code = 'PLAN_CHANGED'
$stop.data | Add-Member -NotePropertyMembers @{
    astra_round=1; request_observation=10; observation_id=12; route_check='stop'; target_id=2
    action=1; failed_action=2; failed_action_observation=11; expected_y_m=0; actual_y_m=-0.09; error_y_m=-0.09
}
$review, $route, $stop | ForEach-Object { $_ | ConvertTo-Json -Depth 6 -Compress } |
    Add-Content -LiteralPath $core -Encoding Ascii
$firstEnd = New-Event plugin 6 62 attempt.finished 44 | ConvertFrom-Json
$firstEnd.reason_code = 'PLAN_UNSAFE'
$conflictingEnd = New-Event plugin 7 63 attempt.finished 44 | ConvertFrom-Json
$conflictingEnd.reason_code = 'CORE_LOST'
@(
    New-Event plugin 5 59 attempt.requested 44
    $firstEnd | ConvertTo-Json -Compress
    $conflictingEnd | ConvertTo-Json -Compress
) | Add-Content -LiteralPath $plugin -Encoding Ascii
$roundExport = & (Join-Path $Bin 'dockpilot-diag.exe') export 123 44
$rows = $roundExport | ConvertFrom-Json
$reply = ($rows | Where-Object event -eq 'astra.review').data
$checkedRoute = ($rows | Where-Object { $_.event -eq 'astra.route' -and $_.data.route_check -eq 'validate' }).data
$measuredStop = ($rows | Where-Object { $_.event -eq 'astra.route' -and $_.data.route_check -eq 'stop' }).data
if ($LASTEXITCODE -or $roundExport -match 'PRIVATE' -or $reply.model -ne 'gpt-6.3-astra' -or
    $reply.actions[0].direction -ne -1 -or $reply.actions[0].trailer_y_m -ne 3 -or
    $reply.astra_round -ne 1 -or $reply.request_observation -ne $checkedRoute.request_observation -or
    $checkedRoute.observation_id -ne 11 -or $checkedRoute.failed_action -ne 1 -or
    $checkedRoute.available_m -ne 0.4 -or $checkedRoute.required_m -ne 0.8 -or $checkedRoute.adopted) {
    throw 'Lost or unsanitized Astra round evidence'
}
if ($measuredStop.astra_round -ne $reply.astra_round -or $measuredStop.request_observation -ne $reply.request_observation -or
    $measuredStop.observation_id -ne 12 -or $measuredStop.failed_action_observation -ne 11 -or
    $measuredStop.actual_y_m -ne -0.09 -or $measuredStop.error_y_m -ne -0.09 -or $measuredStop.failed_action -ne 2) {
    throw 'Lost the rejected action or superseding measured stop in the exported attempt'
}
if ($rows[-1].result -ne 'unknown' -or $null -ne $rows[-1].final_reason) {
    throw 'Contradictory terminals cannot become a known outcome'
}

$locked = [IO.File]::Open($core, 'Open', 'ReadWrite', 'Read')
$unrelated = Join-Path $folder 'notes.jsonl'
Set-Content -LiteralPath $unrelated -Value 'keep'
try {
    & .\dockpilot-diag.exe clear
    if ($LASTEXITCODE -ne 0 -or (Test-Path -LiteralPath $plugin) -or !(Test-Path -LiteralPath $core)) {
        throw "clear must remove only closed logs"
    }
} finally { $locked.Dispose() }
& .\dockpilot-diag.exe clear
if ($LASTEXITCODE -ne 0 -or (Test-Path -LiteralPath $core) -or !(Test-Path -LiteralPath $unrelated)) {
    throw "clear must preserve unrelated files"
}

# Also verify the actual serialized schema, including optional null fields.
$probe = & .\host.exe probe
if ($LASTEXITCODE -ne 0) { throw 'probe failed' }
$env:LOCALAPPDATA = Join-Path $Bin $probe
$run = Get-ChildItem (Join-Path $env:LOCALAPPDATA 'DockPilot\logs') -Directory | Select-Object -First 1
$request = Get-ChildItem $run.FullName -Filter 'plugin-*.jsonl' | Get-Content |
    ConvertFrom-Json | Where-Object event -eq 'attempt.requested'
$trace = & .\dockpilot-diag.exe export $run.Name $request.attempt_id | ConvertFrom-Json
if ($LASTEXITCODE -ne 0 -or $trace[-1].gaps -ne 0 -or $trace[-1].result -ne 'rejected') {
    throw 'real probe did not round trip'
}

$startup = $trace | Where-Object event -eq 'plugin.loaded'
if ($startup.mod_version -ne '0.1.0' -or $startup.protocol_version -ne 11 -or
    $startup.game_sdk_version -ne 65538 -or !($startup.PSObject.Properties.Name -contains 'game_build')) {
    throw 'missing version evidence'
}
Get-ChildItem $run.FullName -Filter 'core-*.jsonl' | Remove-Item
$whole = & .\dockpilot-diag.exe export $run.Name | ConvertFrom-Json
if ($whole[-1].gaps -lt 1 -or $whole[-1].missing_instances -ne 1) {
    throw 'missing entire core log was not reported'
}

$child = & .\host.exe quit
if ($LASTEXITCODE -ne 0 -or !$child) { throw 'host did not launch a core' }
$process = Get-Process -Id $child -ErrorAction SilentlyContinue
if ($process -and !$process.WaitForExit(3000)) { throw 'orphaned core after host exit' }

$env:LOCALAPPDATA = Join-Path $Bin ("diag-" + [guid]::NewGuid())
$folder = Join-Path $env:LOCALAPPDATA 'DockPilot\logs\123'
New-Item -ItemType Directory -Path $folder | Out-Null
$sequence = 0
@('attempt.requested', 'authorization.granted', 'authorization.revoked', 'takeover.player', 'attempt.finished') |
    ForEach-Object {
        ++$sequence
        $row = New-Event plugin $sequence $sequence $_ 55 | ConvertFrom-Json
        $row.reason_code = if ($sequence -gt 2) { 'BRAKE' } else { '' }
        $row | Add-Member -NotePropertyName sim_time -NotePropertyValue $sequence
        $row.data | Add-Member -NotePropertyName authorization_id -NotePropertyValue 55
        if ($sequence -eq 3) {
            $row.data | Add-Member -NotePropertyName context -NotePropertyValue @(
                @{ seq=2; mono_us=2; speed_mps=.25; path='PRIVATE'; screenshot='PRIVATE' }
            )
        }
        $row | ConvertTo-Json -Compress -Depth 5
    } | Set-Content -LiteralPath (Join-Path $folder 'plugin-456-0.jsonl') -Encoding Ascii
$raw = & .\dockpilot-diag.exe export 123 55
$trace = $raw | ConvertFrom-Json
if ($trace[-1].result -ne 'takeover' -or $trace[-1].gaps -ne 0 -or
    $trace[2].data.context[0].speed_mps -ne .25 -or $raw -match 'PRIVATE') {
    throw 'wrong takeover outcome or leaked private data'
}

function Get-ControlRun([string]$Scenario) {
    $folder = & .\host.exe $Scenario
    if ($LASTEXITCODE -ne 0 -or !$folder) { throw "$Scenario failed" }
    $env:LOCALAPPDATA = Join-Path $Bin $folder
    Get-ChildItem (Join-Path $env:LOCALAPPDATA 'DockPilot\logs') -Directory | Select-Object -First 1
}

$env:DOCKPILOT_TEST_RECORD = '0'
$run = Get-ControlRun 'exercise'
$trace = & .\dockpilot-diag.exe export $run.Name | ConvertFrom-Json
$command = $trace | Where-Object event -eq 'control.request' | Select-Object -First 1
if (!$command.data.authorization_id -or !$command.data.command_id -or !$command.attempt_id) {
    throw 'missing core command attribution'
}
$attempt = & .\dockpilot-diag.exe export $run.Name $command.attempt_id | ConvertFrom-Json
if ($attempt[-1].result -ne 'incomplete' -or $attempt[-1].gaps -ne 0) {
    throw 'unexpected controlled exercise outcome'
}
$peer = $command.instance_id
$decisions = @($attempt | Where-Object { $_.event -in 'input.applied','input.rejected' })
foreach ($request in ($attempt | Where-Object event -eq 'control.request')) {
    if (!($decisions | Where-Object {
        $_.data.authorization_id -eq $request.data.authorization_id -and
        $_.data.command_id -eq $request.data.command_id -and $_.data.peer_instance_id -eq $peer
    })) { throw 'missing input decision for a command' }
}
$feedback = $attempt | Where-Object { $_.event -eq 'input.feedback' -and $_.data.command_id }
if (!$feedback -or !($attempt.event -contains 'safety.parked')) { throw 'missing subsequent telemetry' }
$end = $attempt | Where-Object event -eq 'authorization.revoked'
if (($attempt | Where-Object { $_.data.context }) -or
    ($feedback | Where-Object { $_.mono_us -gt $end.mono_us -and $null -eq $_.data.speed_mps })) {
    throw 'Routine test stop should keep protection detail without fault history'
}
foreach ($name in 'control.request','input.applied','input.feedback') {
    $events = @($attempt | Where-Object event -eq $name)
    $withDetails = @($events | Where-Object { $null -ne $_.data.speed_mps })
    if (!$withDetails.Count -or $withDetails.Count -eq $events.Count) {
        throw "expected sparse detail for $name by default"
    }
}

foreach ($scenario in 'partial_input','restart_input') {
    $run = Get-ControlRun $scenario
    $partial = & .\dockpilot-diag.exe export $run.Name | ConvertFrom-Json
    $last = $partial | Where-Object event -eq 'safety.last_input'
    $evidence = 'input.applied','input.feedback','safety.last_input','safety.last_feedback'
    if ($last.data.target_brake -ne 1 -or !($partial.event -contains 'takeover.player') -or
        ($partial | Where-Object { $_.event -in $evidence -and $_.data.command_id })) {
        throw "$scenario replaced the last complete brake submission or produced false feedback"
    }
    if (!($partial | Where-Object { $_.event -eq 'input.rejected' -and $_.reason_code -eq 'UNCONFIRMED' -and
        $_.data.command_id })) { throw "Missing decision for the interrupted throttle command in $scenario" }
}

$run = Get-ControlRun 'interruption'
$fault = & .\dockpilot-diag.exe export $run.Name | ConvertFrom-Json
$last = $fault | Where-Object event -eq 'safety.last_input'
$details = & .\dockpilot-diag.exe export $run.Name $last.attempt_id | ConvertFrom-Json
$revoke = $details | Where-Object event -eq 'authorization.revoked'
$before = $revoke.data.context
foreach ($name in 'input.applied','input.feedback') {
    $missing = @($details | Where-Object { $_.event -eq $name -and $_.data.captured_us -and
        $null -eq $_.data.speed_mps -and $_.mono_us -lt $revoke.mono_us })
    if (!$missing.Count) { throw "Expected sparse $name before disconnect" }
    $saved = $before | Where-Object { $_.seq -eq $missing[-1].seq }
    if ($saved.speed_mps -ne .5 -or $saved.target_throttle -le 0 -or
        $saved.captured_us -ne $missing[-1].data.captured_us -or $saved.command_id -ne $missing[-1].data.command_id) {
        throw "Missing pre-disconnect $name evidence"
    }
}
$later = $fault | Where-Object { $_.event -eq 'input.feedback' -and $_.mono_us -gt $last.mono_us }
if (!$last.data.command_id -or $last.data.target_throttle -le 0 -or !($later.data.brake -contains 1)) {
    throw 'missing pre-disconnect input or protection feedback'
}
if (!($fault.event -contains 'bindings.checked') -or !($fault.reason_code -contains 'INVALID_BINDINGS')) {
    throw 'missing binding check evidence'
}

$run = Get-ControlRun 'parking_lost_prompt'
$lost = & .\dockpilot-diag.exe export $run.Name | ConvertFrom-Json
$failure = $lost | Where-Object { $_.event -eq 'control.request' -and $_.reason_code -eq 'UNCONFIRMED' } |
    Select-Object -First 1
$trace = & .\dockpilot-diag.exe export $run.Name $failure.attempt_id | ConvertFrom-Json
$context = @($trace | Where-Object process -eq 'core' | ForEach-Object { if ($_.data.context) { $_.data.context } })
if (!$context.Count -or $context.Count -gt 24 -or !($context | Where-Object target_throttle -gt 0)) {
    throw 'Missing or excessive request history after loss of the parking prompt'
}
foreach ($sample in $context) {
    $command = @($trace | Where-Object { $_.event -eq 'control.request' -and $_.seq -eq $sample.seq })
    if ($command.Count -ne 1 -or $command[0].data.command_id -ne $sample.command_id -or
        $command[0].mono_us -ne $sample.mono_us -or $null -ne $command[0].data.speed_mps -or
        $sample.mono_us -gt $failure.mono_us -or $failure.mono_us - $sample.mono_us -gt 1000000) {
        throw 'Fault history must refer to a recent sparse request on the same attempt'
    }
}
foreach ($trigger in ($lost | Where-Object { $_.data.context })) {
    $local = $lost | Where-Object { $_.instance_id -eq $trigger.instance_id -and
        $_.attempt_id -eq $trigger.attempt_id -and $_.seq -lt $trigger.seq }
    foreach ($sample in $trigger.data.context) {
        if ($local.seq -notcontains $sample.seq) { throw 'Fault history leaked into another attempt' }
    }
}

$env:DOCKPILOT_TEST_RECORD = '1'
$run = Get-ControlRun 'exercise'
$recorded = & .\dockpilot-diag.exe export $run.Name | ConvertFrom-Json
foreach ($name in 'control.request','input.applied','input.feedback') {
    $events = @($recorded | Where-Object event -eq $name)
    if (!$events.Count -or ($events | Where-Object { $null -eq $_.data.speed_mps })) {
        throw "missing detail for $name while recording"
    }
}
