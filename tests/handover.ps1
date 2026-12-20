param([string]$Bin)
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $Bin
$folder = & .\host.exe parking_handover_timeout
if ($LASTEXITCODE) { throw 'Brake handover timeout failed' }
$env:LOCALAPPDATA = Join-Path $Bin $folder
$run = Get-ChildItem "$env:LOCALAPPDATA\DockPilot\logs" -Directory | Select-Object -First 1
$request = Get-ChildItem $run.FullName -Filter 'plugin-*.jsonl' | Get-Content | ConvertFrom-Json |
    Where-Object event -eq 'attempt.requested'
$exports = New-Item -ItemType Directory -Path "$env:LOCALAPPDATA\exports"
& .\dockpilot-diag.exe export $run.Name $request.attempt_id | Set-Content "$exports/attempt.jsonl" -Encoding Ascii
if ($LASTEXITCODE) { throw 'Timeout export failed' }
$report = & "$PSScriptRoot/../tools/report.ps1" -Exports $exports.FullName | ConvertFrom-Json
if ($report.groups.Count -ne 1 -or $report.groups[0].timeouts -ne 1 -or
    $report.groups[0].failures.BLOCKED_TIMEOUT -ne 1 -or $report.groups[0].rejected -ne 0) {
    throw 'Obstacle timeout was lost or counted as an initial refusal'
}
