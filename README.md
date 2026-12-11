# Apex Studio

<!-- installer-download:start -->
[![Download Installer — Windows x64](https://img.shields.io/badge/Download_Installer-Windows_x64-2ea44f?style=for-the-badge)](<https://github.com/brycepeters1999/apex-studio/releases/download/v5.0.7-alpha.1/Apex-Studio-5.0.7-alpha.1-Windows-x64-Installer.zip>)

[Release notes and checksums](<https://github.com/brycepeters1999/apex-studio/releases/tag/v5.0.7-alpha.1>)
<!-- installer-download:end -->

**5.0.7-alpha.1 · Windows x64 · Forza Horizon 6 · Noncommercial source-available alpha**

Apex Studio is a telemetry-driven desktop application for recording, examining,
comparing, and automatically driving laps in Forza Horizon 6. It uses a recorded
reference lap for the racing line and starting speed curve.

This is an experimental alpha. Driving quality varies with the vehicle, tune,
reference lap, track, and game assists. Collisions, missed checkpoints, timing
errors, and controller-driver problems remain possible. This project controls a
video game; it is not software for a real vehicle.

## Features

- Closed-loop steering, throttle, braking, and driven-wheel traction control.
- A rolling speed forecast and a 50 ms lead along the requested speed curve.
- Reference-derived gear speed ranges, with no gear learning from AI laps.
- Optional per-mini-sector speed trials with mini, sector, and full-lap memories.
- Collision recovery that reduces the affected mini and requires three clean
  local passes before a small upward retry.
- Optional throttle/brake correction learning while speed trials are off.
- Live and historical maps, sector colours, actual driven lines, and speed error.
- Lap replay, slow playback, frame stepping, and reference comparison.
- Racing line adjustments, a draggable game overlay, reference recording, and
  telemetry-log import/export.
- An **Info** tab with the same Simplified Technical English text as the
  [user guide](docs/USER_GUIDE.md).

## Requirements

- Windows 10 or 11, 64-bit x64. Other platforms and Windows ARM64 are not supported
  by this alpha package.
- Forza Horizon 6 with UDP Data Out enabled.
- A completed reference lap. Matching-car reference data supplies the car's
  gearing evidence; use the same build and tune for initial validation.
- ViGEmBus for virtual controller output. Telemetry and replay do not require
  automatic driving output.

The optional driver setup opens the original developer's signed ViGEmBus
installer and requests Windows administrator approval. ViGEmBus is a retired
third-party driver. Setup can skip it. No driver installation runs in the tests.

## Install the Windows package

1. Obtain the `Apex-Studio-5.0.7-alpha.1-Windows-x64-Installer.zip` release asset.
2. Compare its SHA-256 checksum with `SHA256SUMS.txt`.
3. Extract the entire ZIP.
4. Double-click `Installer.bat`.
5. Choose an empty install folder. The default is a per-user Programs folder.
6. Accept or skip the optional virtual-controller driver setup.

The package includes Python 3.12, NumPy, SciPy, and vgamepad. App setup works
offline; the optional driver download requires an internet connection.
Setup creates a desktop shortcut. Keep the installed files together.

The package contains **no reference laps, personal vehicle profiles, telemetry
logs, saved tunes, user settings, calibration data, or local data-path pointer**.
Create your own reference lap before engaging automatic driving.

## First use

1. In Forza, enable Data Out to `127.0.0.1` on UDP port `7777`.
2. Use the same UDP port in Apex Studio.
3. Select manual transmission without clutch in the game.
4. Record a complete clean reference lap with F9, then select it in Apex Studio.
5. Follow the steering-calibration instructions if calibration is needed.
6. Start with speed trials off. Check the requested speed, actual speed, and line.
7. Press F8 to engage or disengage Apex.

Keep the game's ABS option on if you want its ABS to control wheel lock. Apex
currently sends brake-pressure requests to the game; its earlier custom ABS
experiments are not the current live control strategy.

### Default keys

| Key | Action |
| --- | --- |
| F6 | Start/stop steering calibration |
| F7 | Show/hide the map overlay |
| F8 | Engage/disengage automatic driving |
| F9 | Start/stop reference recording |
| Left / Right | Step replay when paused |

The app can bring the game forward and send B/A menu commands while it waits
for an active race. Physical steering, throttle, or brake input can take over;
controller menu buttons do not disengage it.

## Learning and data

**Speed trials OFF:** use the unadjusted reference speed baseline, including the
50 ms speed lead. Saved trial settings and timing memories remain available.

**Speed trials ON:** apply the saved mini-sector percentages and test speed
changes. The slider sets the starting percentage, from -20% to +40% in 0.1% steps.
Clean fastest laps can replace the speed baseline without replacing geometry.

**Learn throttle / brake corrections:** when trials are off, eligible completed
laps adjust bounded position-based pedal corrections. Turning learning off
retains existing corrections. This is not grip learning, neural training, or a
stored vehicle-response model.

Installed app data normally lives in `%LOCALAPPDATA%\Apex Studio\data`.
Unsaved vehicle learning is working data; use named **Save learning** values
for data you want to keep. At a new driving session, automatic cleanup keeps
the five most recent completed sessions plus the active session, and expires
older unsaved run history. It preserves reference laps, track setup,
calibration, and explicit named saves.

**Known alpha limitation:** named vehicle saves include vehicle and mini-sector
trial data, but do not yet include the separate pedal-correction map. Do not
assume that a named save contains that map. Export only data you intend to share.

## Run from source

Install official CPython 3.12 for Windows with Tcl/Tk support, then run:

```powershell
py -3.12 -m venv .venv
.venv\Scripts\python.exe -m pip install --only-binary=numpy,scipy -r requirements.txt
.venv\Scripts\python.exe -m apex_ai.studio_native
```

The source tree uses its own ignored `data` folder unless you explicitly provide
`data-location.txt`. Never commit that pointer or the data it selects.
Automatic driving still requires the virtual-controller driver.
Unlike NumPy and SciPy, vgamepad is distributed as a source package. Its pip
installation can open its bundled ViGEmBus driver installer on Windows. Use the
packaged Windows release if you prefer Apex's separate optional driver step.

## Test and build

```powershell
.venv\Scripts\python.exe -m pip install --only-binary=:all: -r requirements-test.txt
.venv\Scripts\python.exe -m unittest discover -s tests -v
.venv\Scripts\python.exe tools\export_guide.py --check
.venv\Scripts\python.exe tools\audit_release.py . --kind source
.venv\Scripts\python.exe tools\build_release.py --runtime-root PATH_TO_CLEAN_RUNTIME_CACHE --output dist
```

The build accepts a clean runtime cache with `bundled-python` and
`bundled-packages` folders. Runtimes and binaries are release assets, not source
files in Git. The build selects files explicitly, scans for private data, and
writes source/installer ZIPs, a file-hash manifest, and checksums.
See [BUILDING](docs/BUILDING.md), [testing](docs/TESTING.md), and the
[alpha release notes](docs/RELEASE_NOTES.md).

CI runs tests on Windows. It does not publish releases or upload user data.

## License and attribution

Retain [LICENSE](LICENSE), [NOTICE](NOTICE), and the files under `Licences`.
The controller includes code from
[Talon Townsend's Ziggy Racer](https://github.com/talontownsend/ziggy-racer)
under **PolyForm Noncommercial 1.0.0**. This distribution preserves those
noncommercial terms and required notices. It is not presented as an MIT-licensed
or unrestricted commercial release. Third-party runtime components retain
their own license terms and notices.

The documentation uses
[ASD-STE100 Issue 9](https://www.asd-ste100.org/assets/files/ASD-STE100_ISSUE9.pdf)
as a writing reference. This is not a certification claim.

Apex Studio is an independent project and is not an official Forza product.
