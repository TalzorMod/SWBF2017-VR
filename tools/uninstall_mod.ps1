param(
    [string]$GameDir = '',
    [switch]$IncludeConfigAndLog
)

$ErrorActionPreference = 'Stop'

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

if ([string]::IsNullOrWhiteSpace($GameDir) -or -not (Test-Path $GameDir)) {
    throw "Game directory not found. Pass -GameDir '<path to your STAR WARS Battlefront II folder>'."
}

$targets = @((Join-Path $GameDir 'dinput8.dll'))
if ($IncludeConfigAndLog) {
    $targets += (Join-Path $GameDir 'swbf2vr.ini')
    $targets += (Join-Path $GameDir 'swbf2vr.log')
    $targets += (Join-Path $GameDir 'swbf2vr.prev.log')
    $targets += (Join-Path $GameDir 'swbf2vr_crash.log')
    $targets += (Join-Path $GameDir 'swbf2vr_weapons.txt')
}

foreach ($t in $targets) {
    if (Test-Path $t) {
        Remove-Item -Path $t -Force
        Write-Host "Removed $t" -ForegroundColor Yellow
    } else {
        Write-Host "Not present: $t" -ForegroundColor DarkGray
    }
}
