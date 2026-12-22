# Downloads every tool needed to build the firmware and the Windows app into
# .buildtools/ (git-ignored). Safe to re-run; finished steps are skipped.
#
#   powershell -ExecutionPolicy Bypass -File tools\setup.ps1
#
# Only prerequisite on the machine: git.
. (Join-Path $PSScriptRoot 'env.ps1')
$ProgressPreference = 'SilentlyContinue'
[Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12

function Get-File($Url, $Dest) {
    if (Test-Path $Dest) { return }
    Write-Host "Downloading $Url"
    New-Item -ItemType Directory -Force (Split-Path -Parent $Dest) | Out-Null
    Invoke-WebRequest -Uri $Url -OutFile "$Dest.part" -UseBasicParsing
    Move-Item "$Dest.part" $Dest
}

New-Item -ItemType Directory -Force $BuildTools, $env:IDF_TOOLS_PATH, $env:PIP_CACHE_DIR, $env:IDF_COMPONENT_CACHE_PATH | Out-Null

# --- ESP-IDF ---------------------------------------------------------------
if (-not (Test-Path (Join-Path $env:IDF_PATH 'tools\idf.py'))) {
    Write-Host "Cloning ESP-IDF $IdfVersion (this takes a while)"
    git -c core.longpaths=true clone --depth 1 --branch $IdfVersion --recurse-submodules --shallow-submodules `
        -c core.longpaths=true https://github.com/espressif/esp-idf.git $env:IDF_PATH
    if ($LASTEXITCODE -ne 0) { throw 'ESP-IDF clone failed' }
}

# --- Python (Espressif's embeddable build, lives inside .buildtools) -------
if (-not (Test-Path $IdfPython)) {
    $zip = Join-Path $env:IDF_TOOLS_PATH "dist\idf-python-$IdfPythonVer-embed-win64.zip"
    Get-File "https://dl.espressif.com/dl/idf-python/idf-python-$IdfPythonVer-embed-win64.zip" $zip
    Expand-Archive -Path $zip -DestinationPath $IdfPythonDir -Force
}
$env:PATH = "$IdfPythonDir;$env:PATH"

# --- Toolchain + Python environment for the ESP32-S3 ------------------------
$idfTools = Join-Path $env:IDF_PATH 'tools\idf_tools.py'
& $IdfPython $idfTools install --targets=esp32s3
if ($LASTEXITCODE -ne 0) { throw 'idf_tools install failed' }
& $IdfPython $idfTools install-python-env
if ($LASTEXITCODE -ne 0) { throw 'idf_tools install-python-env failed' }

# --- w64devkit (gcc for the Windows companion app) --------------------------
if (-not (Test-Path (Join-Path $W64DevkitBin 'gcc.exe'))) {
    $sfx = Join-Path $BuildTools "cache\w64devkit-x64-$W64DevkitVer.7z.exe"
    Get-File "https://github.com/skeeto/w64devkit/releases/download/v$W64DevkitVer/w64devkit-x64-$W64DevkitVer.7z.exe" $sfx
    & $sfx "-o$BuildTools" -y | Out-Null
    if (-not (Test-Path (Join-Path $W64DevkitBin 'gcc.exe'))) { throw 'w64devkit extraction failed' }
}

Write-Host "`nTooling ready in $BuildTools. Build with tools\build.ps1"
