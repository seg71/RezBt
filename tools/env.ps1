# Dot-source this file to get a shell where all tooling comes from .buildtools/.
# Nothing is installed outside the repository; caches are redirected as well.
$ErrorActionPreference = 'Stop'

$RepoRoot   = Split-Path -Parent $PSScriptRoot
$BuildTools = Join-Path $RepoRoot '.buildtools'

$IdfVersion      = 'v5.5.2'
$IdfPythonVer    = '3.11.2'
$W64DevkitVer    = '2.12.1'

$env:IDF_PATH                 = Join-Path $BuildTools 'esp-idf'
$env:IDF_TOOLS_PATH           = Join-Path $BuildTools 'espressif'
$env:IDF_COMPONENT_CACHE_PATH = Join-Path $BuildTools 'cache\idf-components'
$env:PIP_CACHE_DIR            = Join-Path $BuildTools 'cache\pip'
$env:PYTHONNOUSERSITE         = '1'
$env:IDF_PYTHON_ENV_PATH      = $null
$env:MSYSTEM                  = $null   # ESP-IDF refuses to run when started from Git Bash

$IdfPythonDir = Join-Path $env:IDF_TOOLS_PATH "tools\idf-python\$IdfPythonVer"
$IdfPython    = Join-Path $IdfPythonDir 'python.exe'
$W64DevkitBin = Join-Path $BuildTools 'w64devkit\bin'

function Enter-IdfEnvironment {
    if (-not (Test-Path $IdfPython)) { throw "Tooling missing. Run tools\setup.ps1 first." }
    $env:PATH = "$IdfPythonDir;$env:PATH"
    . (Join-Path $env:IDF_PATH 'export.ps1') | Out-Null
}
