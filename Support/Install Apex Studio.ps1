[CmdletBinding()]
param(
    [string]$InstallDirectory,
    [string]$PreviousInstall,
    [string]$WorkingVehicles,
    [switch]$SkipDriverPrompt,
    [switch]$NoLaunch,
    [string]$ShortcutDirectory,
    [string]$DataDirectory,
    [switch]$ElevatedInstall
)

$ErrorActionPreference = 'Stop'
$source = Split-Path -Parent $PSScriptRoot
if (-not $InstallDirectory) {
    Add-Type -AssemblyName Microsoft.VisualBasic
    $default = Join-Path $env:LOCALAPPDATA 'Programs\Apex Studio'
    $InstallDirectory = [Microsoft.VisualBasic.Interaction]::InputBox(
        'Enter the folder where Apex Studio should be installed.',
        'Install Apex Studio 5.0.7-alpha.1', $default)
    if (-not $InstallDirectory.Trim()) { exit 0 }
}
$destination = [IO.Path]::GetFullPath([Environment]::ExpandEnvironmentVariables($InstallDirectory.Trim().Trim('"')))
if ($destination -eq [IO.Path]::GetPathRoot($destination) -or
    $destination.TrimEnd('\') -eq $source.TrimEnd('\') -or
    $destination.StartsWith($source.TrimEnd('\')+'\',[StringComparison]::OrdinalIgnoreCase)) {
    throw 'Choose a new folder outside the extracted setup files.'
}
if (Test-Path -LiteralPath $destination) {
    if (!(Test-Path -LiteralPath $destination -PathType Container) -or
        @(Get-ChildItem -LiteralPath $destination -Force).Count) {
        throw "The install folder is not empty. Choose a different folder: $destination"
    }
}
if ($WorkingVehicles -and !$PreviousInstall) { throw 'Working vehicle transfer needs a previous install.' }
if (!$DataDirectory) { $DataDirectory = Join-Path $env:LOCALAPPDATA 'Apex Studio\data' }
$DataDirectory = [IO.Path]::GetFullPath($DataDirectory)
if (!$ElevatedInstall) {
    $protectedRoots = @([Environment]::GetFolderPath('ProgramFiles'),
                        [Environment]::GetFolderPath('ProgramFilesX86'))
    $protected = $protectedRoots | Where-Object {
        $_ -and $destination.StartsWith($_.TrimEnd('\')+'\',[StringComparison]::OrdinalIgnoreCase)
    }
    $identity = [Security.Principal.WindowsIdentity]::GetCurrent()
    $admin = [Security.Principal.WindowsPrincipal]::new($identity).IsInRole(
        [Security.Principal.WindowsBuiltInRole]::Administrator)
    if ($protected -and !$admin) {
        function QuoteLiteral([string]$value) { "'" + $value.Replace("'","''") + "'" }
        $command = '& ' + (QuoteLiteral $PSCommandPath) + ' -NoLaunch -ElevatedInstall'
        $command += ' -InstallDirectory ' + (QuoteLiteral $destination)
        $command += ' -DataDirectory ' + (QuoteLiteral $DataDirectory)
        $shortcutFolder = if ($ShortcutDirectory) { $ShortcutDirectory } else { [Environment]::GetFolderPath('Desktop') }
        $command += ' -ShortcutDirectory ' + (QuoteLiteral $shortcutFolder)
        if ($PreviousInstall) { $command += ' -PreviousInstall ' + (QuoteLiteral $PreviousInstall) }
        if ($WorkingVehicles) { $command += ' -WorkingVehicles ' + (QuoteLiteral $WorkingVehicles) }
        if ($SkipDriverPrompt) { $command += ' -SkipDriverPrompt' }
        $encoded = [Convert]::ToBase64String([Text.Encoding]::Unicode.GetBytes(
            '$ErrorActionPreference="Stop"; try { '+$command+'; exit 0 } catch { Write-Error $_; exit 1 }'))
        $installer = Start-Process -FilePath powershell.exe -ArgumentList @('-NoProfile','-ExecutionPolicy','Bypass','-EncodedCommand',$encoded) -Verb RunAs -Wait -PassThru
        if ($installer.ExitCode -ne 0) { throw 'Elevated Apex Studio setup failed.' }
        if (!$NoLaunch) {
            Start-Process -FilePath (Join-Path $destination '.venv\Scripts\pythonw.exe') -ArgumentList @('apex_ai/studio_native.py') -WorkingDirectory $destination -WindowStyle Hidden | Out-Null
        }
        exit 0
    }
}
if ($PreviousInstall) {
    $PreviousInstall = (Get-Item -LiteralPath $PreviousInstall).FullName
    if ($destination.StartsWith($PreviousInstall.TrimEnd('\')+'\',[StringComparison]::OrdinalIgnoreCase)) {
        throw 'Choose an install folder outside the previous copy.'
    }
    if (Test-Path -LiteralPath $DataDirectory) {
        if (@(Get-ChildItem -LiteralPath $DataDirectory -Force).Count) {
            throw "The Apex data folder already contains data: $DataDirectory"
        }
    }
}

New-Item -ItemType Directory -Path $destination -Force | Out-Null
foreach ($name in @('apex_ai','assets','Licences','Support','Installer.bat','README_FIRST_APEX5.txt','README.md','LICENSE','NOTICE','docs')) {
    Copy-Item -LiteralPath (Join-Path $source $name) -Destination $destination -Recurse
}
$runtime = Join-Path $destination '.runtime'
New-Item -ItemType Directory -Path $runtime -Force | Out-Null
foreach ($name in @('bundled-python','bundled-packages')) {
    Copy-Item -LiteralPath (Join-Path $source ".runtime\$name") -Destination $runtime -Recurse
}

if ($PreviousInstall) {
    $oldData = Join-Path $PreviousInstall 'data'
    New-Item -ItemType Directory -Path $DataDirectory -Force | Out-Null
    Get-ChildItem -LiteralPath $oldData -Force | Copy-Item -Destination $DataDirectory -Recurse -Force
    $reports = Join-Path $PreviousInstall 'reports'
    if (Test-Path -LiteralPath $reports -PathType Container) {
        Copy-Item -LiteralPath $reports -Destination (Split-Path -Parent $DataDirectory) -Recurse -Force
    }
}
Set-Content -LiteralPath (Join-Path $destination 'data-location.txt') -Value $DataDirectory -Encoding UTF8

$setupArguments = @('-NoProfile','-ExecutionPolicy','Bypass','-File',(Join-Path $destination 'Support\Setup.ps1'))
if ($SkipDriverPrompt) { $setupArguments += '-SkipDriverPrompt' }
if ($ShortcutDirectory) { $setupArguments += @('-ShortcutDirectory',$ShortcutDirectory) }
& powershell.exe @setupArguments
if ($LASTEXITCODE -ne 0) { throw 'Apex Studio setup failed. See the setup log in the installed data folder.' }

$python = Join-Path $destination '.venv\Scripts\python.exe'
if ($PreviousInstall) {
    $transferArguments = @((Join-Path $destination 'Support\Migrate Apex Data.py'),$PreviousInstall,$destination,$DataDirectory)
    if ($WorkingVehicles) { $transferArguments += @('--working-vehicles',$WorkingVehicles) }
    Push-Location -LiteralPath $destination
    try {
        & $python @transferArguments
        if ($LASTEXITCODE -ne 0) { throw 'Apex data transfer verification failed.' }
    } finally { Pop-Location }
}

if (!$NoLaunch) {
    $launcher = Join-Path $destination '.venv\Scripts\pythonw.exe'
    Start-Process -FilePath $launcher -ArgumentList @('apex_ai/studio_native.py') -WorkingDirectory $destination -WindowStyle Hidden | Out-Null
}
Write-Host "Installed Apex Studio in $destination"
