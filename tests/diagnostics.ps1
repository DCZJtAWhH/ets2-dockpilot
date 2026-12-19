param([string]$Bin)
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $Bin
$env:LOCALAPPDATA = Join-Path $Bin ("diag-" + [guid]::NewGuid())
$folder = Join-Path $env:LOCALAPPDATA 'DockPilot\logs\123'
New-Item -ItemType Directory -Path $folder | Out-Null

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
if ($startup.mod_version -ne '0.1.0' -or $startup.protocol_version -ne 5 -or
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
        $row | ConvertTo-Json -Compress
    } | Set-Content -LiteralPath (Join-Path $folder 'plugin-456-0.jsonl') -Encoding Ascii
$raw = & .\dockpilot-diag.exe export 123 55
$trace = $raw | ConvertFrom-Json
if ($trace[-1].result -ne 'takeover' -or $trace[-1].gaps -ne 0 -or $raw -match 'PRIVATE') {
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
foreach ($name in 'control.request','input.applied','input.feedback') {
    $events = @($attempt | Where-Object event -eq $name)
    $withDetails = @($events | Where-Object { $null -ne $_.data.speed_mps })
    if (!$withDetails.Count -or $withDetails.Count -eq $events.Count) {
        throw "expected sparse detail for $name by default"
    }
}

$run = Get-ControlRun 'interruption'
$fault = & .\dockpilot-diag.exe export $run.Name | ConvertFrom-Json
$last = $fault | Where-Object event -eq 'safety.last_input'
$later = $fault | Where-Object { $_.event -eq 'input.feedback' -and $_.mono_us -gt $last.mono_us }
if (!$last.data.command_id -or $last.data.target_throttle -le 0 -or !($later.data.brake -contains 1)) {
    throw 'missing pre-disconnect input or protection feedback'
}
if (!($fault.event -contains 'bindings.checked') -or !($fault.reason_code -contains 'INVALID_BINDINGS')) {
    throw 'missing binding check evidence'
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
