[CmdletBinding()]
param([string]$DesktopDirectory)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$entry = Join-Path $root 'Installer.bat'
$icon = Join-Path $root 'assets\apex.ico'
if (-not (Test-Path $entry)) { throw "Missing launcher entry: $entry" }
$desktop = if ($DesktopDirectory) { $DesktopDirectory } else { [Environment]::GetFolderPath('Desktop') }
New-Item -ItemType Directory -Path $desktop -Force | Out-Null
$shortcut = Join-Path $desktop 'Apex Studio.lnk'
$shell = New-Object -ComObject WScript.Shell
$link = $shell.CreateShortcut($shortcut)
$link.TargetPath = $entry
$link.WorkingDirectory = $root
$link.Description = 'Launch Apex Studio'
$link.WindowStyle = 7
if (Test-Path $icon) { $link.IconLocation = $icon }
$link.Save()
Write-Host "Desktop shortcut created: $shortcut"
