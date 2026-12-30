param(
    [string]$GameDir = '',
    [ValidateSet('default', 'vision_pro', 'quest3', 'steamvr')]
    [string]$Preset = 'default',
    [switch]$Force
)

$ErrorActionPreference = 'Stop'
$RepoRoot = Split-Path -Parent $PSScriptRoot
$DllSrc = Join-Path $RepoRoot 'build\dinput8.dll'

if (-not (Test-Path $DllSrc)) {
    throw "Built dinput8.dll not found at $DllSrc. Build the project first."
}

if ([string]::IsNullOrWhiteSpace($GameDir)) {
    $Candidates = @(
        'C:\Program Files (x86)\Steam\steamapps\common\STAR WARS Battlefront II',
        'C:\Program Files\EA Games\STAR WARS Battlefront II',
        'C:\Program Files (x86)\Origin Games\STAR WARS Battlefront II',
        'C:\Program Files\Epic Games\STARWARSBattlefrontII',
        'C:\Games\STAR WARS Battlefront II'
    )
    foreach ($c in $Candidates) {
        if (Test-Path (Join-Path $c 'starwarsbattlefrontii.exe')) {
            $GameDir = $c
            break
        }
    }
}

if ([string]::IsNullOrWhiteSpace($GameDir) -or -not (Test-Path (Join-Path $GameDir 'starwarsbattlefrontii.exe'))) {
    throw "starwarsbattlefrontii.exe not found. Pass -GameDir '<path to your STAR WARS Battlefront II folder>'."
}

$running = Get-Process -Name 'starwarsbattlefrontii' -ErrorAction SilentlyContinue
if ($running) {
    throw "Close STAR WARS Battlefront II before installing dinput8.dll."
}

$DllDst = Join-Path $GameDir 'dinput8.dll'
Copy-Item -Path $DllSrc -Destination $DllDst -Force
Write-Host "Installed $DllDst" -ForegroundColor Green

$PresetMap = @{
    'default'    = 'presets\swbf2vr_default.ini'
    'vision_pro' = 'presets\swbf2vr_apple_vision_pro_krvr.ini'
    'quest3'     = 'presets\swbf2vr_quest3_virtual_desktop.ini'
    'steamvr'    = 'presets\swbf2vr_steamvr.ini'
}
$PresetSrc = Join-Path $RepoRoot $PresetMap[$Preset]
$IniDst = Join-Path $GameDir 'swbf2vr.ini'

if ($Force -or -not (Test-Path $IniDst)) {
    if (Test-Path $PresetSrc) {
        Copy-Item -Path $PresetSrc -Destination $IniDst -Force
        Write-Host "Installed preset '$Preset' -> $IniDst" -ForegroundColor Green
    } else {
        throw "Preset file not found: $PresetSrc"
    }
} else {
    Write-Host "Preserved existing $IniDst (use -Force to overwrite)" -ForegroundColor Yellow
}
