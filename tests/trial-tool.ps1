param([string]$Bin)
$ErrorActionPreference = 'Stop'
$dir = Join-Path $Bin ("trial-save-" + [guid]::NewGuid())
$slot = Join-Path $dir 'profiles/4142/save/6'
New-Item -ItemType Directory -Path $slot | Out-Null
$info = New-Item -Path "$slot/info.sii" -ItemType File
$info.LastWriteTime = [datetime]'2026-12-20 13:53:35'
$tool = "$PSScriptRoot/../tools/trial.ps1"
function Read-Slot {
    & $tool Verify -Profiles "$dir/profiles" -GameLog "$dir/game.log.txt" -Saved '2026-12-20 13:53:35'
}
'Loading save. path: <MEMFILE><UFS>/steam/profiles/4142/save/6/game.sii' | Set-Content "$dir/game.log.txt"
if ((Read-Slot) -ne '4142/save/6') { throw 'Missing loaded slot' }
$dir = (Resolve-Path $dir).Path
$env:LOCALAPPDATA = $dir
$profile = New-Item -ItemType Directory "$dir/steam_profiles/4142"
$device = @'
device joy2 `di8.dockpilot`
input j_steer `joy2.steering`
input j_throttle `joy2.throttle`
input j_brake `joy2.brake`
mix gearup `joy2.up?0`
mix geardown `joy2.down?0`
mix parkingbrake `joy2.park?0`
'@
$plugins = New-Item -ItemType Directory -Path "$dir/bin/win_x64/plugins" -Force
foreach ($file in 'dockpilot.dll','dockpilot-core.exe','opencv_world4120.dll') {
    Copy-Item -LiteralPath "$Bin/$file" -Destination $plugins
}
'M4 7 1 1 5428.5 -22408 25932 -.25 5 1 .3 .12 .2 15 1 0' | Set-Content "$dir/plan"
function Set-Trial {
    & $tool Prepare -Bin $Bin -Game $dir -Profiles "$dir/profiles" -GameLog "$dir/game.log.txt" -Saved '2026-12-20 13:53:35' -Confirmed -Plan "$dir/plan"
}
function Read-Bindings {
    & $tool Bindings -Profiles "$dir/profiles" -GameLog "$dir/game.log.txt" -Saved '2026-12-20 13:53:35'
}
$device.Replace('joy2.up?0','mouse.button_right?0') | Set-Content "$profile/controls.sii"
try { Read-Bindings; throw 'Missed lost shift up' } catch { if ($_ -notmatch 'UNVERIFIED_BINDINGS up') { throw } }
$device | Set-Content "$profile/controls.sii"
$check = Read-Bindings
if ($check.slot -ne '6' -or $check.bindings -ne 'FILE_CHECK_PASSED' -or (Test-Path "$dir/DockPilot")) {
    throw 'Invalid offline binding check or unexpected files'
}
$device.Replace('mix parkingbrake','mix quickpark') | Set-Content "$profile/controls.sii"
try { Set-Trial; throw 'Bound to skip parking' } catch { if ($_ -notmatch 'UNVERIFIED_BINDINGS') { throw } }
$device | Set-Content "$profile/controls.sii"
Set-Trial
if (!(Test-Path "$dir/DockPilot/trial.txt")) { throw 'Missing trial plan' }
function Test-Standby {
    $start = (Get-Date).AddMinutes(-1)
    $run = $start.ToFileTimeUtc()
    function Get-Process($Name) {
        $path = if ($Name -eq 'eurotrucks2') { Join-Path $dir bin/win_x64/eurotrucks2.exe }
                else { "$plugins\dockpilot-core.exe" }
        [pscustomobject]@{Path=$path;StartTime=$start}
    }
    $log = New-Item -ItemType Directory "$dir/DockPilot/logs/$run"
    $folder = New-Item -ItemType Directory "$dir/DockPilot/recordings"
    @{event='trial.preflight';utc=[datetime]::UtcNow.ToString('o');recording_id='1'
      data=@{sample_epoch=2;sample_job=1}} | ConvertTo-Json -Compress | Set-Content "$log/core-$run-1.jsonl"
    $params = @{Game=$dir;Bin=$Bin;Profiles="$dir/profiles";GameLog="$dir/game.log.txt";Saved='2026-12-20 13:53:35'}
    $header = New-Object byte[] 1024
    [Text.Encoding]::ASCII.GetBytes('DPR9').CopyTo($header,0)
    [BitConverter]::GetBytes(744).CopyTo($header,4)
    [IO.File]::WriteAllBytes("$folder/1.dpr", $header)
    try { & $tool Standby @params -Confirmed; throw 'Accepted old recording' }
    catch { if ($_ -notmatch 'INVALID_RECORDING') { throw } }
    if (Test-Path "$dir/DockPilot/trial.ready") { throw 'Premature confirmation' }
    $header[3] = 67
    [IO.File]::WriteAllBytes("$folder/1.dpr", $header)
    & $tool Standby @params -Confirmed | Out-Null
    if ((Get-Content "$dir/DockPilot/trial.ready") -ne "$run 7 1 2 1 $run") { throw 'Wrong confirmation' }
    $device.Replace('mix gearup','mix quickpark') | Set-Content "$profile/controls.sii"
    try { & $tool Standby @params -Confirmed; throw 'Accepted changed bindings' }
    catch { if ($_ -notmatch 'UNVERIFIED_BINDINGS') { throw } }
    if (Test-Path "$dir/DockPilot/trial.ready") { throw 'Stale confirmation' }
}
Test-Standby
& $tool Stop
if (Test-Path "$dir/DockPilot/trial.txt") { throw 'Stale plan' }
'Loading save. path: <MEMFILE><UFS>/steam/profiles/4142/save/8/game.sii' | Add-Content "$dir/game.log.txt"
try { Read-Slot; throw 'Accepted stale slot' } catch { if ($_ -notmatch 'WRONG_SAVE') { throw } }
Copy-Item $slot "$dir/profiles/4142/save/9" -Recurse
try { Read-Slot; throw 'Accepted ambiguous save' } catch { if ($_ -notmatch 'AMBIGUOUS_SAVE') { throw } }
Add-Type -AssemblyName System.Drawing
$view = New-Object Drawing.Bitmap 3840,2160
$g = [Drawing.Graphics]::FromImage($view)
$white = [Drawing.Brushes]::White
$g.FillRectangle($white,1860,180,50,15)
$g.FillRectangle($white,1010,1870,50,15)
$g.FillRectangle($white,1200,1020,60,20)
$g.FillRectangle($white,1660,1170,220,20)
$menu = "$PSScriptRoot/../tools/trial-load.ps1"
try {
    $view.Save("$dir/list.png")
    if ((& $menu -Reference "$dir/list.png" -Row 4 -Image "$dir/list.png") -ne 4) { throw 'Missed save' }
    $g.FillRectangle($white,1200,1258,60,20)
    $g.FillRectangle($white,1660,1408,220,20)
    $view.Save("$dir/duplicate.png")
    try { & $menu "$dir/list.png" 4 "$dir/duplicate.png"; throw 'Clicked duplicate' }
    catch { if ($_ -notmatch 'AMBIGUOUS_SAVE') { throw } }
    $g.Clear([Drawing.Color]::Black)
    $view.Save("$dir/unknown.png")
    try { & $menu "$dir/list.png" 4 "$dir/unknown.png"; throw 'Clicked unknown menu' }
    catch { if ($_ -notmatch 'UNKNOWN_MENU') { throw } }
} finally { $g.Dispose(); $view.Dispose() }
