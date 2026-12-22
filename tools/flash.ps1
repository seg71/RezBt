# Flashes firmware + drive image.
#
#   powershell -ExecutionPolicy Bypass -File tools\flash.ps1 -Port COM5
#
# The board has no USB-serial chip. To get a serial port either
#   - hold BOOT while plugging it in, or
#   - run "pcapp\build\RezBt.exe --bootloader" while the dongle is in PC mode.
# Re-plug the dongle after flashing.
param([Parameter(Mandatory = $true)][string]$Port)
. (Join-Path $PSScriptRoot 'env.ps1')
Enter-IdfEnvironment
Push-Location $RepoRoot
try {
    idf.py -p $Port flash
    if ($LASTEXITCODE -ne 0) { throw 'Flashing failed' }
} finally {
    Pop-Location
}
