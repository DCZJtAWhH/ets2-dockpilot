# Optional local regression. The source recordings are private and not part of CTest.
param([Parameter(Mandatory)][string]$Survey, [Parameter(Mandatory)][string]$ShortSurvey)
$ErrorActionPreference = 'Stop'
$surveyProfile = Get-Content -LiteralPath "$PSScriptRoot/../calibration/surveys/lyon-tradeaux.json" -Raw | ConvertFrom-Json
$rows = @(Get-Content -LiteralPath $Survey | ConvertFrom-Json)
$frames = @($rows | Where-Object frame_us)
if ($rows.Count -ne 7373 -or $frames.Count -ne 1426 -or
    ($rows | Where-Object { $_.recording_id -ne $surveyProfile.reference_recording -or $_.accepted -or $_.target_id }) -or
    ($frames | Where-Object { !$_.survey })) { throw 'Wrong source, missing frames or driving evidence changed' }
$index = @{}
foreach ($row in $frames) { $index[[int]$row.observation_id] = $row }
$view = $surveyProfile.reference_view
$box = $index[$view.observation_id].survey
if ($box.outlines -ne 1 -or $box.arcs_px.Count -ne 6 -or $box.front_rad -ge 0 -or
    $index[3750].survey.outlines -or $index[3753].survey.outlines -or $index[4366].survey.outlines) {
    throw 'Full or occluded parking marker misclassified'
}
foreach ($i in 0..5) {
    foreach ($axis in 0..1) {
        if ([Math]::Abs($box.arcs_px[$i][$axis] - $view.arc_centroids_px[$i][$axis]) -gt 2) {
            throw 'Reference parking marker moved'
        }
    }
}
if ($index[5477].survey.side -ne 'white' -or $index[5481].survey.side -ne 'green' -or
    $index[5481].survey.prompt -ne 'skip' -or $index[5488].survey.prompt -ne 'engine_off' -or
    $index[5519].survey.prompt -ne 'shutting_down') { throw 'Lost prompt transition' }
$stop = $index[$surveyProfile.manual_stop.observation_id]
$events = @($frames | Where-Object { $_.survey.acceptance_onset_us })
if ($events.Count -ne 1 -or $events[0].observation_id -ne 5542 -or
    $events[0].survey.acceptance_onset_us -ne $stop.frame_us -or $stop.survey.prompt -ne 'unload' -or
    !$stop.connected -or !$stop.parking_brake -or [Math]::Abs($stop.speed_mps) -ge 0.05) {
    throw 'Unexpected acceptance evidence'
}
foreach ($axis in 0..2) {
    if ([Math]::Abs($stop.survey.trailer_sdk_local_m_rad[$axis] - $surveyProfile.manual_stop.trailer_sdk_local_m_rad[$axis]) -gt 0.001) {
        throw 'Trailer reference changed'
    }
}
$negative = @(Get-Content -LiteralPath $ShortSurvey | ConvertFrom-Json | Where-Object frame_us)
if ($negative.Count -ne 5 -or ($negative | Where-Object {
    $_.recording_id -ne '625160167945' -or !$_.survey -or $_.survey.outlines -or
    $_.survey.prompt -eq 'unload' -or $_.survey.acceptance_onset_us
})) { throw 'Short recording regression' }
'Verified Lyon Tradeaux references and prompt transition.'
