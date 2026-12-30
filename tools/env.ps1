param(
    [string]$ToolsRoot = (Join-Path (Split-Path -Parent (Split-Path -Parent $PSScriptRoot)) 'tools')
)

$ToolDirs = @(
    (Join-Path $ToolsRoot 'llvm-mingw\bin'),
    (Join-Path $ToolsRoot 'cmake\bin'),
    (Join-Path $ToolsRoot 'ninja'),
    (Join-Path $ToolsRoot 'mingit\cmd'),
    (Join-Path $ToolsRoot 'python')
)
foreach ($d in $ToolDirs) {
    if ((Test-Path $d) -and ($env:PATH -notlike "*$d*")) {
        $env:PATH = "$d;$env:PATH"
    }
}
Write-Host "Portable toolchain PATH configured from $ToolsRoot" -ForegroundColor Cyan
