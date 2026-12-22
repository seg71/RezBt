# Builds the Windows companion app and then the firmware (which embeds the app
# in its read-only drive image).
#
#   powershell -ExecutionPolicy Bypass -File tools\build.ps1 [-AppOnly]
param([switch]$AppOnly)
. (Join-Path $PSScriptRoot 'env.ps1')

# --- Windows app ---------------------------------------------------------------
if (-not (Test-Path (Join-Path $W64DevkitBin 'gcc.exe'))) { throw 'Tooling missing. Run tools\setup.ps1 first.' }
$savedPath = $env:PATH
$env:PATH = "$W64DevkitBin;$env:PATH"
$app = Join-Path $RepoRoot 'pcapp'
$out = Join-Path $app 'build'
New-Item -ItemType Directory -Force $out | Out-Null
Push-Location $app
try {
    windres rezbt.rc -O coff -o build\rezbt.res
    if ($LASTEXITCODE -ne 0) { throw 'windres failed' }
    gcc -std=gnu17 -Os -s -Wall -Wextra -Wno-unused-parameter -municode -mwindows -static `
        main.c dongles.c audio.c settings.c build\rezbt.res -o build\RezBt.exe `
        -lhid -lsetupapi -lole32 -lcomctl32 -lshell32 -luuid
    if ($LASTEXITCODE -ne 0) { throw 'Windows app build failed' }
} finally {
    Pop-Location
    $env:PATH = $savedPath
}
Write-Host "Built $out\RezBt.exe ($([int]((Get-Item "$out\RezBt.exe").Length / 1KB)) KB)"
if ($AppOnly) { return }

# --- Firmware ------------------------------------------------------------------
Enter-IdfEnvironment
Push-Location $RepoRoot
try {
    idf.py build
    if ($LASTEXITCODE -ne 0) { throw 'Firmware build failed' }
} finally {
    Pop-Location
}
