param(
    [string]$Version = ''
)

$ErrorActionPreference = 'Stop'
$RepoRoot = Split-Path -Parent $PSScriptRoot
if ([string]::IsNullOrWhiteSpace($Version)) {
    $verHeader = Get-Content (Join-Path $RepoRoot 'src\common\version.hpp') -Raw
    if ($verHeader -match 'SWBF2VR_VERSION_STRING\s+"([^"]+)"') {
        $Version = $Matches[1]
    } else {
        throw 'Could not parse SWBF2VR_VERSION_STRING from src\common\version.hpp'
    }
}
$DllSrc = Join-Path $RepoRoot 'build\dinput8.dll'

if (-not (Test-Path $DllSrc)) {
    throw "Built dinput8.dll not found at $DllSrc. Run 'cmake --build build' first."
}

$DistDir = Join-Path $RepoRoot 'dist'
$StageName = "SWBF2017-VR-v$Version-win64"
$StageDir = Join-Path $DistDir $StageName
$ZipPath = Join-Path $DistDir "$StageName.zip"

if (Test-Path $StageDir) { Remove-Item -Recurse -Force $StageDir }
if (Test-Path $ZipPath) { Remove-Item -Force $ZipPath }
New-Item -ItemType Directory -Path $StageDir -Force | Out-Null
New-Item -ItemType Directory -Path (Join-Path $StageDir 'presets') -Force | Out-Null

Copy-Item -Path $DllSrc -Destination (Join-Path $StageDir 'dinput8.dll')
Copy-Item -Path (Join-Path $RepoRoot 'presets\swbf2vr_default.ini') -Destination (Join-Path $StageDir 'swbf2vr.ini')
Copy-Item -Path (Join-Path $RepoRoot 'presets\*.ini') -Destination (Join-Path $StageDir 'presets')

foreach ($doc in @('README.md', 'README_DE.md', 'CHANGELOG.md', 'LICENSE')) {
    $p = Join-Path $RepoRoot $doc
    if (Test-Path $p) {
        Copy-Item -Path $p -Destination (Join-Path $StageDir $doc)
    }
}

$dllHash = (Get-FileHash (Join-Path $StageDir 'dinput8.dll') -Algorithm SHA256).Hash
Set-Content -Path (Join-Path $StageDir 'SHA256SUMS.txt') -Value "$dllHash  dinput8.dll" -Encoding ASCII

Compress-Archive -Path (Join-Path $StageDir '*') -DestinationPath $ZipPath -CompressionLevel Optimal
$zipHash = (Get-FileHash $ZipPath -Algorithm SHA256).Hash
$zipLen = (Get-Item $ZipPath).Length
$dllLen = (Get-Item $DllSrc).Length

Write-Host "Packaged: $ZipPath ($zipLen bytes)" -ForegroundColor Green
Write-Host "ZIP SHA256: $zipHash" -ForegroundColor Cyan
Write-Host "DLL SHA256: $dllHash ($dllLen bytes)" -ForegroundColor Cyan
