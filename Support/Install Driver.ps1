# Optional Windows kernel driver installation. Asks for explicit consent and invokes UAC.
# Uses only the archived ORIGINAL author's GitHub release; never runs silently.
[CmdletBinding()]
param()
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$driverUrl = 'https://github.com/nefarius/ViGEmBus/releases/download/v1.22.0/ViGEmBus_1.22.0_x64_x86_arm64.exe'
$dataLocation = Join-Path $root 'data-location.txt'
$driverDownloads = if (Test-Path -LiteralPath $dataLocation -PathType Leaf) {
    Join-Path (Get-Content -LiteralPath $dataLocation -Raw).Trim() 'driver-downloads'
} else { Join-Path $root '.runtime\downloads' }
$driverFile = Join-Path $driverDownloads 'ViGEmBus_1.22.0_x64_x86_arm64.exe'
function Has-ViGEmBus {
    try {
        $devices = @(Get-CimInstance -ClassName Win32_PnPEntity -ErrorAction Stop | Where-Object {
            ($_.Name -match 'ViGEm|Nefarius Virtual Gamepad Emulation Bus') -or
            ($_.PNPDeviceID -match 'ViGEmBus')
        })
        return ($devices.Count -gt 0)
    } catch {
        return $false
    }
}
try {
    if (Has-ViGEmBus) { Write-Host 'ViGEmBus already detected. No installation needed.'; exit 0 }
    Add-Type -AssemblyName System.Windows.Forms
    $message = @'
APEX AI uses ViGEmBus to create a virtual Xbox controller.

ViGEmBus is an older, retired Windows driver. Installing it changes the Windows driver configuration and requires administrator approval (UAC). A reboot may be required.

Download the original developer's final 1.22.0 installer from GitHub and open its normal installer now?

Choose No to skip; APEX AI will still open, but driving inputs may not work until you install the driver.
'@
    $answer = [System.Windows.Forms.MessageBox]::Show($message, 'Install virtual controller driver?', 'YesNo', 'Question', 'Button2')
    if ($answer -ne [System.Windows.Forms.DialogResult]::Yes) {
        Write-Host 'Virtual controller driver installation skipped by user.'
        exit 0
    }
    $parent = Split-Path -Parent $driverFile
    New-Item -ItemType Directory -Path $parent -Force | Out-Null
    if (-not (Test-Path $driverFile)) {
        [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
        Write-Host 'Downloading official ViGEmBus v1.22.0 setup from nefarius/ViGEmBus...'
        Invoke-WebRequest -Uri $driverUrl -UseBasicParsing -MaximumRedirection 10 -OutFile "$driverFile.partial" -TimeoutSec 180
        Move-Item "$driverFile.partial" $driverFile -Force
    }
    $sig = Get-AuthenticodeSignature -FilePath $driverFile
    if ($sig.Status -ne 'Valid') {
        throw "Driver installer signature is not valid ($($sig.Status)). Installation has been blocked. Use the official GitHub release page manually."
    }
    Write-Host "Signed driver installer publisher: $($sig.SignerCertificate.Subject)"
    # Native installer is always visible and Windows prompts for elevated permission.
    Write-Host 'Opening the original driver installer; approve Windows UAC if you wish to install it.'
    $install = Start-Process -FilePath $driverFile -Verb RunAs -Wait -PassThru
    Write-Host "Driver installer finished with exit code $($install.ExitCode)."
    if ($install.ExitCode -notin @(0, 1641, 3010)) { throw "Driver installer did not report success (exit $($install.ExitCode))." }
    if (Has-ViGEmBus) { Write-Host 'ViGEmBus detected.' }
    else { Write-Host 'Driver is not yet visible; finish its installer or restart Windows if required.' }
    exit 0
} catch {
    Write-Warning "Virtual controller driver setup incomplete: $($_.Exception.Message)"
    Write-Host 'The launcher can still run. To retry, use Support\Install Driver.bat.'
    exit 1
}
