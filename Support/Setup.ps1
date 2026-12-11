# APEX AI - one-click, no-existing-Python-required Windows bootstrap.
# Only changes this extracted folder (plus an optional, user-approved ViGEmBus install).
# PowerShell 5.1 / Windows 10 or 11; no administrator rights required for Python packages.
[CmdletBinding()]
param([switch]$SkipDriverPrompt, [string]$ShortcutDirectory)
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
$root = Split-Path -Parent $PSScriptRoot
$uvVersion = '0.13.5'
$uvSha256 = 'a38b8d1902b7cfbc76b423ba1bb456f623f42064cdc72628b6075b89afd1019a'
$uvUrl = "https://releases.astral.sh/github/uv/releases/download/$uvVersion/uv-x86_64-pc-windows-msvc.zip"
$toolsDir = Join-Path $root '.runtime\tools'
$downloadsDir = Join-Path $root '.runtime\downloads'
$uvExe = Join-Path $toolsDir 'uv.exe'
$venvPython = Join-Path $root '.venv\Scripts\python.exe'
$venvPythonw = Join-Path $root '.venv\Scripts\pythonw.exe'
$requirements = Join-Path $root 'apex_ai\requirements.txt'
$dataLocation = Join-Path $root 'data-location.txt'
$logDir = if (Test-Path -LiteralPath $dataLocation -PathType Leaf) {
    (Get-Content -LiteralPath $dataLocation -Raw).Trim()
} else { Join-Path $root 'data' }
$logFile = Join-Path $logDir 'setup.log'
$readyMarker = Join-Path $root '.runtime\setup.complete'
$bundledPython = Join-Path $root '.runtime\bundled-python\python.exe'
$bundledPackages = Join-Path $root '.runtime\bundled-packages'

function Say([string]$message) {
    $entry = ('[{0:yyyy-MM-dd HH:mm:ss}] {1}' -f (Get-Date), $message)
    Write-Host $entry
    Add-Content -Path $logFile -Value $entry -Encoding UTF8
}
function Require-LastExit([string]$action) {
    if ($LASTEXITCODE -ne 0) { throw "$action failed (exit code $LASTEXITCODE)." }
}
function Download-Official([string]$url, [string]$destination) {
    Say "Downloading $(Split-Path $destination -Leaf) from official release..."
    # Explicit TLS >= 1.2 on older Windows PowerShell installations.
    [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
    $partial = "$destination.partial"
    if (Test-Path $partial) { Remove-Item $partial -Force }
    Invoke-WebRequest -Uri $url -UseBasicParsing -MaximumRedirection 10 -OutFile $partial -TimeoutSec 180
    Move-Item -Path $partial -Destination $destination -Force
}
function Verify-UvArchive([string]$path) {
    $actual = (Get-FileHash -Path $path -Algorithm SHA256).Hash.ToLowerInvariant()
    if ($actual -ne $uvSha256) {
        Remove-Item $path -Force -ErrorAction SilentlyContinue
        throw "Downloaded bootstrap checksum failed. Expected $uvSha256, got $actual."
    }
    Say 'Verified uv release SHA-256 checksum.'
}

function Install-BundledRuntime {
    if (-not (Test-Path -LiteralPath $bundledPackages -PathType Container)) {
        throw 'The offline dependency folder is missing. Extract the entire installer ZIP.'
    }
    Say 'Preparing the bundled Python runtime and dependencies...'
    & $bundledPython -m venv --without-pip --copies (Join-Path $root '.venv')
    Require-LastExit 'Bundled Python environment creation'
    $sitePackages = Join-Path $root '.venv\Lib\site-packages'
    Get-ChildItem -LiteralPath $bundledPackages | Copy-Item -Destination $sitePackages -Recurse -Force
}

function Install-DownloadedRuntime {
    if (-not (Test-Path $uvExe)) {
        $archive = Join-Path $downloadsDir 'uv-0.13.5-windows-x64.zip'
        if (-not (Test-Path $archive)) { Download-Official $uvUrl $archive }
        Verify-UvArchive $archive
        $extract = Join-Path $downloadsDir 'uv-extracted'
        if (Test-Path $extract) { Remove-Item $extract -Recurse -Force }
        Expand-Archive -Path $archive -DestinationPath $extract -Force
        $binary = Get-ChildItem -Path $extract -Filter 'uv.exe' -File -Recurse | Select-Object -First 1
        if (-not $binary) { throw 'Official uv release did not contain uv.exe.' }
        Copy-Item -Path $binary.FullName -Destination $uvExe -Force
        Say "Prepared pinned uv $uvVersion locally."
    }
    # Managed Python, wheels, and caches remain inside the extracted app folder.
    $env:UV_PYTHON_INSTALL_DIR = Join-Path $root '.runtime\python'
    $env:UV_PYTHON_BIN_DIR = Join-Path $root '.runtime\bin'
    $env:UV_CACHE_DIR = Join-Path $root '.runtime\cache'
    $env:UV_LINK_MODE = 'copy'
    $env:UV_PYTHON_PREFERENCE = 'only-managed'
    if (Test-Path $venvPython) {
        & $venvPython (Join-Path $PSScriptRoot 'Check Runtime.py') --version-only
        if ($LASTEXITCODE -ne 0) {
            Say 'Old/incompatible Python environment detected; rebuilding the app-specific environment.'
            Remove-Item -Path (Join-Path $root '.venv') -Recurse -Force
        }
    }
    if (-not (Test-Path $venvPython)) {
        Say 'Downloading/managing CPython 3.12 (local to APEX AI)...'
        & $uvExe python install 3.12
        Require-LastExit 'Python 3.12 installation'
        Say 'Creating isolated environment...'
        & $uvExe venv --python 3.12 (Join-Path $root '.venv')
        Require-LastExit 'Virtual environment creation'
    } else {
        Say 'Using existing app-specific Python environment.'
    }
    Say 'Installing/updating APEX 5 vehicle-dynamics and controller dependencies...'
    & $uvExe pip install --python $venvPython -r $requirements
    Require-LastExit 'Dependency installation'
}

try {
    if ($env:PROCESSOR_ARCHITECTURE -eq 'ARM64' -or ($env:PROCESSOR_ARCHITEW6432 -eq 'ARM64')) {
        throw 'This release currently supports x64 Windows. ARM64 is not yet packaged.'
    }
    if (-not [Environment]::Is64BitOperatingSystem) {
        throw 'This release requires 64-bit Windows 10/11.'
    }
    New-Item -ItemType Directory -Path $toolsDir, $downloadsDir, $logDir -Force | Out-Null
    if (Test-Path $readyMarker) { Remove-Item $readyMarker -Force }
    Say 'APEX AI - AUTOMATIC FIRST-RUN SETUP'
    Say 'No existing Python installation is required.'
    if (-not (Test-Path $requirements)) { throw "Missing requirements file: $requirements" }
    if (Test-Path -LiteralPath $bundledPython -PathType Leaf) {
        Install-BundledRuntime
    } else {
        Install-DownloadedRuntime
    }
    # A script file avoids Windows PowerShell 5.1 stripping quotes from python -c arguments.
    & $venvPython (Join-Path $PSScriptRoot 'Check Runtime.py')
    Require-LastExit 'Dependency import check'
    if (-not (Test-Path $venvPythonw)) { throw 'pythonw.exe missing from managed Python environment.' }
    Say 'Creating desktop shortcut...'
    try {
        & (Join-Path $PSScriptRoot 'Create Shortcut.ps1') -DesktopDirectory $ShortcutDirectory
    } catch {
        Say "Warning: desktop shortcut failed ($($_.Exception.Message)). Installer.bat still works."
    }
    # Marker is written only AFTER all Python dependencies import successfully.
    # An interrupted setup cannot accidentally launch a half-installed app.
    Set-Content -Path $readyMarker -Value 'Apex Studio 5.0.7-alpha.1 runtime verified' -Encoding ASCII
    if (-not $SkipDriverPrompt) {
        Say 'Checking Windows virtual-controller driver...'
        & powershell.exe -NoProfile -ExecutionPolicy Bypass -File (Join-Path $PSScriptRoot 'Install Driver.ps1')
        if ($LASTEXITCODE -ne 0) { Say 'Warning: driver setup could not complete. You can retry from Support\Install Driver.bat.' }
    }
    Say 'SETUP COMPLETE. Opening APEX AI.'
    exit 0
} catch {
    $problem = $_.Exception.Message
    Write-Host "`nSETUP FAILED: $problem" -ForegroundColor Red
    try { Add-Content -Path $logFile -Value "SETUP FAILED: $problem" -Encoding UTF8 } catch {}
    Write-Host "See $logFile for earlier steps. Restart Installer.bat to retry." -ForegroundColor Yellow
    exit 1
}
