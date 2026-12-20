param(
    [string]$Build = "$PSScriptRoot\..\build\vs",
    [string]$Output = "$Build\package"
)
$ErrorActionPreference = 'Stop'
$Build = (Resolve-Path -LiteralPath $Build).Path
$cache = @{}
foreach ($line in Get-Content -LiteralPath "$Build\CMakeCache.txt" -Encoding UTF8) {
    if ($line -match '^(\w+):\w+=(.+)$') { $cache[$Matches[1]] = $Matches[2] }
}
$version = $cache.CMAKE_PROJECT_VERSION
$stage = Join-Path $Build ("preview-" + [guid]::NewGuid())
& $cache.CMAKE_COMMAND --install $Build --config Release --prefix $stage
if ($LASTEXITCODE) { throw 'CMake install failed' }
if ((Get-Content -LiteralPath "$stage\calibration\catalog.txt" -Raw).Trim() -cne 'DP1') {
    throw 'Only the empty DP1 catalog is approved for the preview'
}
$hashes = @{}
foreach ($file in Get-ChildItem -LiteralPath $stage -Recurse -File) {
    $hashes[$file.FullName.Substring($stage.Length + 1)] = (Get-FileHash -LiteralPath $file.FullName).Hash
}
$hashes | ConvertTo-Json | Set-Content -LiteralPath "$stage\dockpilot-preview.json" -Encoding UTF8
Copy-Item -LiteralPath "$PSScriptRoot\setup.ps1" -Destination $stage
$project = Split-Path $PSScriptRoot -Parent
Copy-Item -LiteralPath "$project\LICENSE" -Destination $stage
Copy-Item -LiteralPath "$($cache.OpenCV_DIR)\LICENSE" -Destination "$stage\OpenCV-LICENSE"
Copy-Item -LiteralPath "$($cache.SCS_INCLUDE)\..\sdk_license.txt" -Destination $stage
Copy-Item -LiteralPath "$($cache.CMAKE_GENERATOR_INSTANCE)\VC\Redist\MSVC\v143\vc_redist.x64.exe" -Destination $stage
foreach ($file in 'docs\install.md','docs\report.md','tools\report.ps1') {
    New-Item -Path (Split-Path "$stage\$file" -Parent) -ItemType Directory -Force | Out-Null
    Copy-Item -LiteralPath "$project\$file" -Destination "$stage\$file"
}
New-Item -Path $Output -ItemType Directory -Force | Out-Null
$zip = Join-Path $Output "DockPilot-$version-preview-x64.zip"
Compress-Archive -LiteralPath (Get-ChildItem -LiteralPath $stage).FullName -DestinationPath $zip -Force
Get-FileHash -LiteralPath $zip
if ((Split-Path (Resolve-Path -LiteralPath $stage).Path -Parent) -eq $Build -and
    !(Get-ChildItem -LiteralPath $stage -Recurse -Attributes ReparsePoint)) {
    Remove-Item -LiteralPath $stage -Recurse -Force
}
