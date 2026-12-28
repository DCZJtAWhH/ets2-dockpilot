param([string]$Bin)
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $Bin
$site = & .\host.exe parking_record
if ($LASTEXITCODE) { throw 'multi-depot recording failed' }
$env:LOCALAPPDATA = Join-Path $Bin $site
Copy-Item -LiteralPath '.\dockpilot-replay.exe' -Destination $site
$recordings = Get-ChildItem -LiteralPath "$env:LOCALAPPDATA\DockPilot\recordings" -Filter '*.dpr'
$frames = foreach ($file in $recordings) {
    & "$site\dockpilot-replay.exe" replay $file.BaseName | ConvertFrom-Json
    if ($LASTEXITCODE) { throw 'catalog replay failed' }
}
$clear = $frames | Where-Object { $_.world_version -eq 5 -and $_.world_reason -eq 'clear' } | Select-Object -First 1
if (!$clear) { throw 'replay did not load the recorded depot' }
$run = Get-ChildItem "$env:LOCALAPPDATA\DockPilot\logs" -Directory | Select-Object -First 1
$trace = & .\dockpilot-diag.exe export $run.Name | ConvertFrom-Json
$blocked = $trace | Where-Object { $_.event -eq 'observation' -and $_.attempt_id -and
    $_.data.world_reason -eq 'blocked' } | Select-Object -First 1
if (!$blocked) { throw 'missing intrusion during recorded parking attempt' }
$replayed = $frames | Where-Object { $_.recording_id -eq $blocked.recording_id -and
    $_.observation_id -eq $blocked.data.observation_id }
if (!$replayed -or $replayed.world_reason -ne 'blocked' -or $replayed.available_m -ne $blocked.data.available_m -or
    $replayed.required_m -ne $blocked.data.required_m) {
    throw 'replay changed stopping clearance or failed to reproduce the intrusion'
}
$depot = "$site\calibration\5"
$cache = "$depot\1.dps"
$decisions = @(& "$site\dockpilot-replay.exe" decisions $replayed.recording_id | ConvertFrom-Json)
$plan = $trace | Where-Object { $_.event -eq 'maneuver' -and $_.data.path_m -gt 0 } | Select-Object -First 1
$planned = $decisions | Where-Object observation_id -eq $plan.data.observation_id
if ($LASTEXITCODE -or !$plan -or !$planned -or $planned.run_id -ne $run.Name -or
    $planned.attempt_id -ne $plan.attempt_id -or $planned.recording_id -ne $replayed.recording_id -or
    $planned.decision -ne 'planning' -or $planned.plan_id -ne $plan.data.plan_id -or
    $planned.path_m -ne $plan.data.path_m -or $planned.original_command_id -ne $plan.data.command_id -or
    (Test-Path $cache)) {
    throw 'decision replay did not reproduce the first route at its original observation'
}
# The intrusion can arrive on a repeated telemetry sample. Its first
# observation and the worker's first decision need not share an ID.
$held = $trace | Where-Object { $_.event -eq 'maneuver' -and $_.reason_code -eq 'BLOCKED' } | Select-Object -First 1
$wait = $decisions | Where-Object observation_id -eq $held.data.observation_id
if (!$wait -or $wait.decision -ne 'waiting' -or $wait.reason_code -ne 'BLOCKED' -or
    $wait.original_command_id -ne $held.data.command_id -or $wait.world_reason -ne 'blocked' -or
    $wait.original_reason_code -ne 'BLOCKED' -or $wait.countdown -ne 'unknown') {
    throw 'replay missed the wait for an intrusion or assumed a visible countdown'
}
$plugin = Get-ChildItem -LiteralPath $run.FullName -Filter 'plugin-*.jsonl' | Select-Object -First 1
$log = Get-Content -LiteralPath $plugin.FullName
function Assert-UnknownDecisions([string]$reason) {
    $unknown = @(& "$site\dockpilot-replay.exe" decisions $replayed.recording_id | ConvertFrom-Json)
    if ($LASTEXITCODE -or $unknown.Count -ne $decisions.Count -or
        ($unknown | Where-Object { $_.decision -ne 'unknown' -or $_.authorization -ne 'unknown' -or $_.plan_id })) {
        throw "decision replay trusted $reason"
    }
}
foreach ($event in 'authorization.granted','authorization.revoked') {
    $log -notmatch $event | Set-Content -LiteralPath $plugin.FullName -Encoding Ascii
    Assert-UnknownDecisions "missing $event"
    $log + ($log -match $event) | Set-Content -LiteralPath $plugin.FullName -Encoding Ascii
    Assert-UnknownDecisions "duplicate $event"
}
$log | Set-Content -LiteralPath $plugin.FullName -Encoding Ascii
$core = Get-ChildItem -LiteralPath $run.FullName -Filter 'core-*.jsonl' | Select-Object -First 1
$events = Get-Content -LiteralPath $core.FullName
# The advisory changes the search order only. Replay must use the recorded preference.
$events -replace '"prefer_pull":false', '"prefer_pull":true' | Set-Content -LiteralPath $core.FullName -Encoding Ascii
$advised = & "$site\dockpilot-replay.exe" decisions $replayed.recording_id | ConvertFrom-Json |
    Where-Object observation_id -eq $plan.data.observation_id
if ($LASTEXITCODE -or !$advised.prefer_pull -or $advised.decision -ne 'planning') {
    throw 'lost preferred strategy during replay'
}
function Assert-UnknownPlan([string]$field, [string]$value) {
    $events | ForEach-Object {
        if ($_ -match '"event":"maneuver"' -and $_ -match ('"command_id":' + $plan.data.command_id + ',')) {
            $_ -replace ('"' + $field + '":[^,]+'), ('"' + $field + '":' + $value)
        } else { $_ }
    } | Set-Content -LiteralPath $core.FullName -Encoding Ascii
    $rows = @(& "$site\dockpilot-replay.exe" decisions $replayed.recording_id | ConvertFrom-Json)
    $changed = $rows | Where-Object observation_id -eq $plan.data.observation_id
    $other = $rows | Where-Object observation_id -eq $held.data.observation_id
    if ($LASTEXITCODE -or !$changed -or $changed.decision -ne 'unknown' -or $changed.authorization -ne 'unknown' -or
        $changed.plan_id -or $other.decision -ne 'waiting' -or $other.authorization -ne 'recorded') {
        throw "decision replay did not isolate maneuver $field=$value"
    }
}
foreach ($field in 'target_id','world_version','authorization_id') {
    Assert-UnknownPlan $field '999'
    Assert-UnknownPlan $field 'null'
}
# A hold at a direction change can retain plan 1, zero direction and an empty reason.
Assert-UnknownPlan 'segment' '1'
Assert-UnknownPlan 'segment' 'null'
Assert-UnknownPlan 'progress_m' '0'
Assert-UnknownPlan 'reference_mps' '0'
$events -replace '"path_m":[0-9.]+', '"path_m":123' | Set-Content -LiteralPath $core.FullName -Encoding Ascii
$changed = & "$site\dockpilot-replay.exe" decisions $replayed.recording_id | ConvertFrom-Json |
    Where-Object observation_id -eq $plan.data.observation_id
if ($LASTEXITCODE -or !$changed -or $changed.original_path_m -ne 123 -or $changed.path_m -ne $plan.data.path_m) {
    throw 'replay should recompute the route independently from the logged path length'
}
$events + ($events -match '"event":"maneuver"') | Set-Content -LiteralPath $core.FullName -Encoding Ascii
Assert-UnknownDecisions 'duplicate maneuvers'
foreach ($fault in 'job','time','stop','missing age') {
    $events | ForEach-Object {
        if ($fault -eq 'job') { $_ -replace '"job_id":\d+', '"job_id":0' }
        elseif ($fault -eq 'time' -and $_ -match '"event":"maneuver"') { $_ -replace '"mono_us":\d+', '"mono_us":1' }
        elseif ($fault -eq 'stop') { $_ -replace '"stop":false', '"stop":true' }
        elseif ($fault -eq 'missing age') { $_ -replace '"age_us":[0-9.]+', '"age_us":null' }
        else { $_ }
    } | Set-Content -LiteralPath $core.FullName -Encoding Ascii
    Assert-UnknownDecisions "conflicting $fault evidence"
}
$events | Set-Content -LiteralPath $core.FullName -Encoding Ascii
& "$site\dockpilot-replay.exe" precompute $replayed.recording_id $replayed.observation_id
if (!$LASTEXITCODE -or (Get-ChildItem $depot -Include *.dps,*.tmp -Recurse)) {
    throw 'precomputed a blocked observation or left partial files'
}
$profile = "$depot\profile.txt"
$settings = Get-Content -LiteralPath $profile -Raw
Set-Content -LiteralPath $profile -Encoding Ascii -Value ($settings -replace '^0 ', '12 ')
& "$site\dockpilot-replay.exe" precompute $clear.recording_id $clear.observation_id
if (!$LASTEXITCODE -or (Test-Path $cache)) { throw 'accepted a different calibration origin' }
Set-Content -LiteralPath $profile -Encoding Ascii -Value $settings
& "$site\dockpilot-replay.exe" precompute $clear.recording_id 999999
if (!$LASTEXITCODE -or (Test-Path $cache)) { throw 'used another observation when evidence was missing' }
& "$site\dockpilot-replay.exe" precompute $clear.recording_id $clear.observation_id
if ($LASTEXITCODE -or !(Test-Path -LiteralPath $cache) -or !(Get-Item -LiteralPath $cache).Length) {
    throw 'cannot precompute the recorded target in the matching depot'
}
Set-Content -LiteralPath $cache -Encoding Ascii -Value 'keep'
$ErrorActionPreference = 'Continue'
$refusal = & "$site\dockpilot-replay.exe" precompute $clear.recording_id $clear.observation_id 2>&1
$ErrorActionPreference = 'Stop'
if (!$LASTEXITCODE -or (Get-Content -LiteralPath $cache) -ne 'keep' -or (Get-ChildItem $depot -Filter '*.tmp')) {
    throw 'overwrote an existing cache or left partial files'
}
if ("$refusal" -notmatch 'cache') { throw 'reported a recording error for an existing cache' }
$next = $trace | Where-Object { $_.event -eq 'observation' -and $_.data.world_version -eq 1 -and
    $_.data.frame_us } | Select-Object -First 1
if (!$next -or $next.data.observation_id -le 1 -or $recordings.Count -lt 2) {
    throw 'missing second depot recording'
}
$match = $frames | Where-Object { $_.recording_id -eq $next.recording_id -and
    $_.observation_id -eq $next.data.observation_id }
if (!$match -or $match.frame_us -ne $next.data.frame_us) { throw 'wrong frame after recording split' }
if ($match.required_m -ne $next.data.required_m -or $match.available_m -ne $next.data.available_m) {
    throw 'replay of a manual frame changed clearance after exit'
}
& "$site\dockpilot-replay.exe" frame $next.recording_id $next.data.observation_id
if ($LASTEXITCODE -or !(Test-Path "$($next.recording_id)-$($next.data.observation_id).png")) {
    throw 'cannot extract logged observation from second depot'
}
foreach ($scenario in 'parking_slow_frame','parking_slow_start') {
    $slow = & .\host.exe $scenario
    if ($LASTEXITCODE) { throw "missed brake handover or player takeover in $scenario" }
    $env:LOCALAPPDATA = Join-Path $Bin $slow
    $run = Get-ChildItem "$env:LOCALAPPDATA\DockPilot\logs" -Directory | Select-Object -First 1
    $trace = & .\dockpilot-diag.exe export $run.Name | ConvertFrom-Json
    $suspended = @($trace | Where-Object event -eq 'recording.suspended')
    $exit = $trace | Where-Object event -eq 'takeover.player'
    if ($LASTEXITCODE -or $suspended.Count -ne 1 -or $suspended[0].reason_code -ne 'LOW_RATE' -or
        !$exit.attempt_id -or $suspended[0].attempt_id -ne $exit.attempt_id -or $suspended[0].mono_us -gt $exit.mono_us) {
        throw "a telemetry gap in $scenario did not suspend recording before exit"
    }
}
$again = & .\host.exe parking_attempts
if ($LASTEXITCODE) { throw 'failed to restart parking after takeover' }
$env:LOCALAPPDATA = Join-Path $Bin $again
$run = Get-ChildItem "$env:LOCALAPPDATA\DockPilot\logs" -Directory | Select-Object -First 1
$trace = & .\dockpilot-diag.exe export $run.Name | ConvertFrom-Json
$starts = @($trace | Where-Object event -eq 'attempt.requested')
$observed = @($trace | Where-Object event -eq 'observation')
$first = $observed | Where-Object attempt_id -eq $starts[0].attempt_id | Select-Object -First 1
$second = $observed | Where-Object attempt_id -eq $starts[1].attempt_id | Select-Object -First 1
$manual = $observed | Where-Object { !$_.attempt_id -and $_.mono_us -gt $first.mono_us -and
    $_.mono_us -lt $second.mono_us } | Select-Object -First 1
if ($LASTEXITCODE -or $starts.Count -ne 2 -or !$first.recording_id -or !$second.recording_id -or
    !$manual.recording_id -or $first.recording_id -eq $second.recording_id -or
    $manual.recording_id -in $first.recording_id,$second.recording_id) {
    throw 'recordings mixed two attempts or the manual adjustment between them'
}
$firstFrames = @(& .\dockpilot-replay.exe replay-attempt $run.Name $first.attempt_id | ConvertFrom-Json)
if ($LASTEXITCODE -or !$firstFrames.Count -or
    !($firstFrames | Where-Object world_reason -eq 'blocked') -or
    ($firstFrames | Where-Object { $_.run_id -ne $run.Name -or $_.attempt_id -ne $first.attempt_id -or
        $_.recording_id -ne $first.recording_id -or $_.observation_id -ge $manual.data.observation_id })) {
    throw 'expected only the first interrupted parking attempt'
}
$folder = Join-Path $env:LOCALAPPDATA 'DockPilot\recordings'
$firstPath = Join-Path $folder "$($first.recording_id).dpr"
# A partial ownership header cannot identify an attempt. A different game run
# may reuse its monotonic attempt number.
$bytes = [IO.File]::ReadAllBytes($firstPath)
[IO.File]::WriteAllBytes("$folder\900.dpr", $bytes[0..38])
[BitConverter]::GetBytes([uint64]123).CopyTo($bytes, 24)
[IO.File]::WriteAllBytes("$folder\901.dpr", $bytes)
& .\dockpilot-replay.exe clear-attempt $run.Name $first.attempt_id
if ($LASTEXITCODE -or (Test-Path -LiteralPath $firstPath) -or !(Test-Path "$folder\900.dpr") -or
    !(Test-Path "$folder\901.dpr") -or !(Test-Path "$folder\$($manual.recording_id).dpr")) {
    throw 'attempt clearing must preserve partial headers, manual samples and other runs'
}
$secondFrames = @(& .\dockpilot-replay.exe replay-attempt $run.Name $second.attempt_id | ConvertFrom-Json)
if ($LASTEXITCODE -or !($secondFrames | Where-Object frame_us) -or
    ($secondFrames | Where-Object { $_.recording_id -ne $second.recording_id -or
        ($_.frame_us -and $_.frame_us -lt $second.attempt_id) -or
        ($_.captured_us -and $_.captured_us -lt $second.attempt_id) -or
        $_.observation_id -le $manual.data.observation_id })) {
    throw 'second attempt was not independently replayable'
}
$slow = & .\host.exe parking_slow_disk
if ($LASTEXITCODE) { throw 'slow recording disk interrupted driving or takeover' }
$env:LOCALAPPDATA = Join-Path $Bin $slow
$run = Get-ChildItem "$env:LOCALAPPDATA\DockPilot\logs" -Directory | Select-Object -First 1
$trace = & .\dockpilot-diag.exe export $run.Name | ConvertFrom-Json
$exit = $trace | Where-Object event -eq 'takeover.player'
$sampled = @($trace | Where-Object { $_.event -eq 'recording.sampled' -and $_.attempt_id -eq $exit.attempt_id })
if ($LASTEXITCODE -or $sampled.Count -ne 1 -or !$sampled[0].recording_id -or !$exit.attempt_id -or
    $sampled[0].mono_us -ge $exit.mono_us -or ($trace | Where-Object event -eq 'recording.failed')) {
    throw 'expected image sampling without stopping the recording before player takeover'
}
$frames = @(& .\dockpilot-replay.exe replay $sampled[0].recording_id | ConvertFrom-Json)
$skipped = $frames | Where-Object observation_id -eq $sampled[0].data.observation_id
if ($LASTEXITCODE -or !$skipped.captured_us -or $skipped.frame_us -or
    !($frames | Where-Object { $_.frame_us -gt $sampled[0].mono_us }) -or
    $frames[-1].observation_id - $frames[0].observation_id + 1 -ne $frames.Count) {
    throw 'expected continuous telemetry and resumed images after a slow write'
}
$failed = & .\host.exe parking_record_failure
if ($LASTEXITCODE) { throw 'recording failure interrupted driving or takeover' }
$env:LOCALAPPDATA = Join-Path $Bin $failed
$run = Get-ChildItem "$env:LOCALAPPDATA\DockPilot\logs" -Directory | Select-Object -First 1
$trace = & .\dockpilot-diag.exe export $run.Name | ConvertFrom-Json
$failure = @($trace | Where-Object event -eq 'recording.failed')
if ($LASTEXITCODE -or $failure.Count -ne 1 -or !$failure[0].recording_id -or
    $failure[0].reason_code -ne 'WRITE_FAILED' -or $failure[0].data.observation_id -ne 1 -or
    $trace[-1].unknown_attempts -ne 0 -or !($trace | Where-Object event -eq 'takeover.player') -or
    ($trace | Where-Object { $_.data.world_reason -eq 'blocked' -and $_.recording_id })) {
    throw 'failed recording must identify the first missing observation without creating an attempt'
}
# Only the recording failure survived, outside any driving attempt.
$only = $failure[0]
$only.attempt_id = $null
$only.run_id = '123'
$only.seq = 1
$folder = New-Item -ItemType Directory -Path "$env:LOCALAPPDATA\DockPilot\logs\123"
$only | ConvertTo-Json -Depth 4 -Compress | Set-Content -Encoding Ascii "$folder\core-$($only.instance_id)-0.jsonl"
$trace = & .\dockpilot-diag.exe export 123 | ConvertFrom-Json
if ($LASTEXITCODE -or $trace[0].recording_id -ne $only.recording_id -or $trace[-1].unknown_attempts -ne 0) {
    throw 'standalone recording failure was counted as a driving attempt'
}
$root = & .\host.exe record
if ($LASTEXITCODE) { throw 'record host failed' }
$env:LOCALAPPDATA = Join-Path $Bin $root
$folder = Join-Path $env:LOCALAPPDATA 'DockPilot\recordings'
$attempt = Get-ChildItem -LiteralPath $folder -Filter '*.dpr' | Select-Object -First 1
if (!$attempt) { throw 'missing recorded attempt' }
$data = & .\dockpilot-replay.exe replay $attempt.BaseName | ConvertFrom-Json
if ($LASTEXITCODE -or $data[0].speed_mps -ne -2.5 -or $data[0].truck_y_m -ne -21.5 -or
    $data[0].trailer_axle_type -ne 'fixed' -or $data[0].trailer_wheels -ne 4 -or
    $data[0].drawbar_m -ne 8 -or $data[0].axle_z_m -ne 5 -or $data[0].trailer_steer_known_mask -ne 15 -or
    $data[0].sim_time -ne 42000 -or $data[0].visual_reason -ne 'no_frame' -or
    $data[0].destination_city -ne 'city' -or $data[0].destination_company -ne 'company') {
    throw 'did not reproduce the SDK sample'
}
# The host wrote one sample without an image. Remove the appended wheel snapshot
# to reproduce DPR4-6, retaining the old count and model values verbatim.
$bytes = [IO.File]::ReadAllBytes($attempt.FullName)
$tail = 64 + [BitConverter]::ToUInt32($bytes, 4)
$old = $bytes[0..(64 + 504 - 1)] + $bytes[$tail..($bytes.Length - 1)]
[BitConverter]::GetBytes([uint32]504).CopyTo($old, 4)
foreach ($version in '4', '5', '6') {
    $old[3] = [byte][char]$version
    $path = Join-Path $folder "10$version.dpr"
    if ($version -eq '5') {
        $owner = [BitConverter]::GetBytes([uint64]71) + [BitConverter]::GetBytes([uint64]72)
        [IO.File]::WriteAllBytes($path, $old[0..23] + $owner + $old[24..($old.Length - 1)])
        $row = & .\dockpilot-replay.exe replay-attempt 71 72 | ConvertFrom-Json
    } else {
        [IO.File]::WriteAllBytes($path, $old)
        $row = & .\dockpilot-replay.exe replay "10$version" | ConvertFrom-Json
    }
    if ($LASTEXITCODE -or $row.trailer_wheels -ne 4 -or $row.drawbar_m -ne 8 -or $row.axle_z_m -ne 5 -or
        $row.trailer_axle_type -ne 'unknown' -or $row.trailer_config_reason -ne 'legacy' -or
        $null -ne $row.trailer_steer_known_mask -or $null -ne $row.trailer_mean_z_m) {
        throw "Lost or inferred trailer data in DPR$version"
    }
}
& .\dockpilot-replay.exe precompute $attempt.BaseName $data[0].observation_id
if (!$LASTEXITCODE -or (Get-ChildItem $env:LOCALAPPDATA -Filter '*.dps' -Recurse)) {
    throw 'precomputed without a recorded image or verified target'
}
$run = Get-ChildItem (Join-Path $env:LOCALAPPDATA 'DockPilot\logs') -Directory | Select-Object -First 1
$timeline = & .\dockpilot-diag.exe export $run.Name $attempt.BaseName
$events = @($timeline | ForEach-Object { $_ | ConvertFrom-Json })
$obs = $events | Where-Object event -eq 'observation' | Select-Object -First 1
if ($null -ne $obs.attempt_id -or $obs.recording_id -ne $attempt.BaseName -or
    $obs.data.subscribed -ne 1023 -or $obs.data.available -ne 1023 -or
    $obs.data.displayed_gear -ne -1 -or $obs.data.marker_threshold -ne 0.65) {
    throw 'missing instrumentation or confused recording with driving request'
}
if ($LASTEXITCODE -or $obs.data.truck_y_m -ne -21.5 -or $obs.data.visual_reason -ne 'no_frame' -or
    $obs.sim_time -ne 42000 -or $events[-1].result -ne 'observed' -or $events[-1].gaps -ne 0 -or
    ($timeline -match 'destination_city|destination_company')) {
    throw 'observation did not survive privacy-filtered export'
}
$other = Join-Path $folder '123.dpr'
Set-Content -LiteralPath $other -Value 'invalid'
& .\dockpilot-replay.exe replay 123
if (!$LASTEXITCODE) { throw 'invalid recording accepted' }
& .\dockpilot-replay.exe clear $attempt.BaseName
if ($LASTEXITCODE -or (Test-Path -LiteralPath $attempt.FullName) -or !(Test-Path -LiteralPath $other) -or
    !(Test-Path -LiteralPath (Join-Path $env:LOCALAPPDATA 'DockPilot\logs'))) {
    throw 'clear did not isolate one attempt'
}

$images = & .\observe_test.exe
if ($LASTEXITCODE) { throw 'synthetic recording failed' }
$env:LOCALAPPDATA = Join-Path $Bin $images
$tool = Join-Path $Bin 'dockpilot-replay.exe'
Set-Location -LiteralPath $env:LOCALAPPDATA
# The first observation contains one sample. Recreate its original M2 layout
# with a 296-byte telemetry record, before rig geometry was appended.
$bytes = [IO.File]::ReadAllBytes((Resolve-Path 'DockPilot\recordings\42.dpr').Path)
$stride = [BitConverter]::ToUInt32($bytes, 4)
$sampleStart = 40 + 8 + 16 # DPR7 header, command window, observation time and sample count
$tail = $sampleStart + $stride
$lengthOffset = $tail + 56 + 8 # original observation and frame timestamp
$end = $lengthOffset + 8 + [BitConverter]::ToUInt64($bytes, $lengthOffset) - 1
[BitConverter]::GetBytes([uint32]0x31525044).CopyTo($bytes, 0)
[BitConverter]::GetBytes([uint32]296).CopyTo($bytes, 4)
$legacy = $bytes[0..23] + $bytes[48..($sampleStart + 296 - 1)] + $bytes[$tail..$end]
[IO.File]::WriteAllBytes((Join-Path $env:LOCALAPPDATA 'DockPilot\recordings\43.dpr'), $legacy)
$first = & $tool replay 43 | ConvertFrom-Json
if ($LASTEXITCODE -or $first.captured_us -ne 10000 -or $first.truck_x_m -ne 12 -or $first.candidates -ne 1) {
    throw 'lost legacy M2 telemetry or marker'
}
[BitConverter]::GetBytes([uint32]295).CopyTo($legacy, 4)
[IO.File]::WriteAllBytes((Join-Path $env:LOCALAPPDATA 'DockPilot\recordings\43.dpr'), $legacy)
& $tool replay 43 | Out-Null
if (!$LASTEXITCODE) { throw 'unknown telemetry size accepted' }
& $tool frame 42 2
if ($LASTEXITCODE -or !(Test-Path '42-2.png')) { throw 'image extraction failed' }
& $tool frame 42 2
if (!$LASTEXITCODE) { throw 'overwrote existing file' }
$rows = @(& $tool replay 42 | ConvertFrom-Json)
if ($LASTEXITCODE -or !$rows[1].accepted -or $rows[2].visual_reason -ne 'ambiguous') {
    throw 'image replay failed'
}
if ($rows[5].visual_reason -ne 'old_prompt' -or $rows[5].accepted -or $rows[5].job_id -ne 3 -or
    $rows[6].prompt -ne 'none' -or $rows[6].accepted -or $rows[7].visual_reason -ne 'no_marker') {
    throw 'task change, prompt disappearance or occlusion was lost'
}
$profile = 'DockPilot\profile\profile.txt'
$settings = Get-Content -Raw -LiteralPath $profile
foreach ($version in '0', '-1', 'unknown', '1.2') {
    Set-Content -LiteralPath $profile -Encoding Ascii -Value ($settings + $version)
    & $tool replay 42 | Out-Null
    if (!$LASTEXITCODE) { throw "invalid calibration version accepted: $version" }
}
Rename-Item -LiteralPath 'DockPilot\profile\profile.txt' -NewName 'old.txt'
$again = @(& $tool replay 42 | ConvertFrom-Json)
if ($LASTEXITCODE -or $again[1].accepted -or !$again[1].original_accepted -or
    $again[5].original_prompt -ne 'acceptance' -or $again[6].original_prompt -ne 'none' -or
    $again[1].original_marker_x_px -lt 58 -or $again[2].original_candidates -ne 2) {
    throw 'losing calibration must not erase original evidence'
}
