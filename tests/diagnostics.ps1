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
if ($startup.mod_version -ne '0.1.0' -or $startup.protocol_version -ne 1 -or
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
