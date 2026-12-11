# Apex Studio

**Self-driving controller, telemetry and lap analysis for Forza Horizon 6.**

Record a reference lap. Let Apex drive it. Compare every corner.

<!-- installer-download:start -->
[![Download Installer — Windows x64](https://img.shields.io/badge/Download_Installer-Windows_x64-2ea44f?style=for-the-badge)](<https://github.com/brycepeters1999/apex-studio/releases/download/v5.0.7-alpha.1/Apex-Studio-5.0.7-alpha.1-Windows-x64-Installer.zip>)

[Release notes and checksums](<https://github.com/brycepeters1999/apex-studio/releases/tag/v5.0.7-alpha.1>)
<!-- installer-download:end -->

Windows x64 · Forza Horizon 6 · Free to download · Noncommercial source-available alpha

[![Windows checks](https://github.com/brycepeters1999/apex-studio/actions/workflows/tests.yml/badge.svg)](https://github.com/brycepeters1999/apex-studio/actions/workflows/tests.yml)

Apex Studio is a Windows desktop app for self-driving, live telemetry and lap
analysis in Forza Horizon 6. Start with a recorded reference lap, watch Apex drive its racing line,
then inspect the speeds, inputs and sector times that explain the result.

Use it to explore a car's behaviour, compare laps and investigate where time is
gained or lost. You can also use telemetry, recording and replay without engaging
automatic driving.

**This is a public alpha.** Expect setup issues and driving bugs. Your first goal
should be a complete lap with a matching reference and repeatable settings.

[Get your first lap running](#get-your-first-lap-running) ·
[Read the full guide](docs/USER_GUIDE.md) ·
[Report a problem](https://github.com/brycepeters1999/apex-studio/issues/new?template=bug_report.md) ·
[Share a test result](https://github.com/brycepeters1999/apex-studio/issues/new?template=compatibility_report.md)

## What can I do with it?

| Feature | What you can see or try |
| --- | --- |
| Automatic driving | Follow a reference racing line with closed-loop steering, pedals and traction control. |
| Live circuit map and overlay | Follow the car's position, control inputs, line error and sector progress. |
| Lap history and comparison | Compare a driven lap with the reference, including actual paths, speeds and inputs. |
| Slow replay and frame stepping | Pause at the point where braking, turn-in or acceleration starts to differ. |
| Mini-sector details | Inspect entry, minimum and exit speed; acceleration, braking, lateral g and line deviation. |
| Racing line adjustments | Shape the line and inspect checkpoint or collision markers. |
| Optional speed trials | Test speed percentages in individual mini-sectors and retain timing memories. |
| Optional pedal corrections | Learn bounded throttle/brake corrections while following reference speeds, separately from speed trials. |

```mermaid
flowchart LR
    A[Record a reference lap] --> B[Select the reference]
    B --> C[Let Apex drive]
    C --> D[Compare laps and sectors]
    D --> E[Adjust and test again]
```

## Get your first lap running

### 1. Install Apex Studio

1. Use **Download Installer** above. Choose the Windows installer ZIP, not a source-code archive.
2. Download `SHA256SUMS.txt` from the same release and compare the installer's SHA-256 checksum.
3. Extract the **entire ZIP**, then run `Installer.bat` inside the extracted folder.
4. Choose an empty install folder. Setup creates a desktop shortcut.
5. Install the optional virtual-controller driver if you want automatic driving and do not already have it.

The package includes Python and app dependencies; you do not need to install
Python yourself. App setup works offline. The optional driver download needs an
internet connection. The initial packaged alpha is **5.0.7-alpha.1**.

The Apex installer is unsigned, so Windows may show a publisher warning.
Checksums confirm that your download matches the published file; they do not
replace a security audit. The driver is separate third-party software and its
installation requests administrator approval.

### 2. Connect the game

| Setting | First-run configuration |
| --- | --- |
| Operating system | Windows 10 or 11, x64 |
| Game | Forza Horizon 6 on PC |
| Data Out | Enabled |
| Data Out address | `127.0.0.1` |
| UDP port | `7777` in both Forza and Apex |
| Transmission for automatic driving | Manual, without clutch |
| ABS | Keep in-game ABS on for the current driving strategy |

Enter a race and confirm that Apex receives live telemetry. For initial testing,
keep the car, build, tune and assists the same as those used for your reference.

### 3. Record and select a reference

1. Use **Start recording** or press **F9**.
2. Complete a clean lap, then press **F9** to stop recording.
3. Use **Change Track** to select the track and completed reference lap.
4. Follow the steering-calibration instructions if calibration is needed.

The download contains no example laps, personal vehicle profiles, user settings
or calibration data. Record your own reference before trying automatic driving.
The reference supplies the starting path and speed curve; matching-car data also
supplies the gearing evidence.

### 4. Drive, then compare

1. Start with **Speed trials OFF** so the first run follows the reference-speed baseline.
2. Press **F8** or click **Engage Apex**. Watch the first run and check its behaviour.
3. Press **F8** again to disengage. Physical steering, throttle or brake input can also take over.
4. Open **Lap history and comparison**, select a lap and inspect the sectors.
5. Zoom into a mini-sector, play or pause the replay, and compare speed, inputs and line error with the reference.

Controller menu buttons do not disengage Apex. When engaging, Apex can bring the
game forward and send B/A menu commands while waiting for an active race.

### Default keys

| Key | Action |
| --- | --- |
| F6 | Start/stop steering calibration |
| F7 | Show/hide the map overlay |
| F8 | Engage/disengage automatic driving |
| F9 | Start/stop reference recording |
| Left / Right | Step through replay when paused |

## Help test the alpha

**A useful first report is: did you install it, receive telemetry and complete a lap?**

Successful tests are useful too. [Share a compatibility result](https://github.com/brycepeters1999/apex-studio/issues/new?template=compatibility_report.md)
with your app/game version, car, PI/class, drivetrain, track, assists and reference
source. Include whether speed trials and pedal learning were enabled. A car's
tune and installed parts can change the result, even when its ID and PI match.

For a fault, [open a bug report](https://github.com/brycepeters1999/apex-studio/issues/new?template=bug_report.md)
with expected behaviour, actual behaviour and steps to reproduce it. Share only
the smallest relevant evidence you intend to make public. Check logs and
screenshots for personal paths, names and unrelated recordings before uploading.

### Validation and compatibility

- The packaged alpha passed an isolated installation, runtime and desktop-shortcut check.
- Automated Windows checks cover controller calculations, collision recovery, UI behaviour, documentation and release tooling.
- Automated checks do not prove lap-time gains, wall clearance or compatibility with every car and track.
- The controls are designed to transfer across cars and tracks. Broader independent testing is still needed.

There is no universal car/track compatibility guarantee or independently verified
performance benchmark for this alpha. Reports from additional setups will help
build a useful compatibility record.

### Common first-run problems

| Symptom | Check first |
| --- | --- |
| No live telemetry | Data Out is enabled, the address/port match, and the game is in an active race. |
| Telemetry works but driving output does not | The virtual-controller driver is installed and the game uses manual transmission without clutch. |
| The car behaves differently from the reference | Car/build/tune, assists, selected reference and steering calibration. Include those details in a report. |
| Overlay visibility differs by display mode | Try borderless/windowed mode for initial overlay testing. |

## Learning and saved data

**Speed trials OFF:** use the unadjusted reference-speed baseline, including its
short speed lead. Saved trial settings and timing memories remain available.

**Speed trials ON:** apply saved mini-sector percentages and test speed changes.
The slider sets the starting percentage from -20% to +40% in 0.1% steps. Clean
fastest laps can replace the speed baseline without replacing the geometry.

**Learn throttle / brake corrections:** eligible completed reference-speed laps
adjust bounded pedal corrections. Learning pauses during speed trials. Turning
pedal learning off retains corrections already learned. No neural-network
training is required.

Recordings and profiles are stored locally. Installed app data normally lives in
`%LOCALAPPDATA%\Apex Studio\data`. Before a new driving session, cleanup keeps the
five most recent completed sessions plus the active session and expires older
unsaved run history. Reference laps, track setup, calibration and explicit named
saves are preserved. Export logs you want to keep before they expire.

Use named **Save learning** values to preserve working vehicle data. **Known alpha
limitation:** named vehicle saves do not yet include the separate pedal-correction
map. Do not assume that a named save contains it.

## Requirements and limitations

- Windows x64 only. ARM64 and non-Windows packages are not supplied.
- ViGEmBus is required for virtual-controller output. Telemetry and replay do not require driving output.
- ViGEmBus is a retired third-party driver; setup can skip it if you only want analysis features.
- Driving quality depends on the car, tune, reference, track and game assists. Crashes, missed checkpoints, timing errors and controller problems remain possible.
- Apex Studio controls a video game. It is not software for a real vehicle.

Read the [full user guide](docs/USER_GUIDE.md), also available in the app's **Info**
tab, and the [alpha release notes](docs/RELEASE_NOTES.md).

## Run from source

Most users should choose the Windows installer above. For source development,
install official CPython 3.12 for Windows with Tcl/Tk support, then run:

```powershell
py -3.12 -m venv .venv
.venv\Scripts\python.exe -m pip install --only-binary=numpy,scipy -r requirements.txt
.venv\Scripts\python.exe -m apex_ai.studio_native
```

The source tree uses its own ignored `data` folder unless you explicitly provide
`data-location.txt`. Never commit that pointer or the data it selects.

Unlike NumPy and SciPy, vgamepad is distributed as a source package. Its pip
installation can open its bundled ViGEmBus driver installer on Windows. The
packaged Windows release provides Apex's separate optional driver step.

## Test and build

Tests do not install a virtual-controller driver or send game controls.

```powershell
.venv\Scripts\python.exe -m pip install --only-binary=:all: -r requirements-test.txt
.venv\Scripts\python.exe -m unittest discover -s tests -v
.venv\Scripts\python.exe tools\export_guide.py --check
.venv\Scripts\python.exe tools\audit_release.py . --kind source
.venv\Scripts\python.exe tools\build_release.py --runtime-root PATH_TO_CLEAN_RUNTIME_CACHE --output dist
```

The build selects files explicitly, checks for private data, and writes
source/installer ZIPs, a file-hash manifest and checksums. Runtimes and binaries
are release assets, not source files in Git. See [BUILDING](docs/BUILDING.md) and
[testing](docs/TESTING.md) for the runtime cache and validation instructions.

CI does not publish software or upload user data. A separate release workflow
keeps the README installer button and release-notes link current.

## License and attribution

Apex Studio is free to download under its existing noncommercial terms. Retain
[LICENSE](LICENSE), [NOTICE](NOTICE) and the files under `Licences`.

The controller includes code from
[Talon Townsend's Ziggy Racer](https://github.com/talontownsend/ziggy-racer)
under **PolyForm Noncommercial 1.0.0**. Third-party runtime components retain
their own license terms and notices. This is noncommercial source-available
software, not an unrestricted commercial release.

The user guide uses
[ASD-STE100 Issue 9](https://www.asd-ste100.org/assets/files/ASD-STE100_ISSUE9.pdf)
as a writing reference, not a certification claim.

Apex Studio is an independent project and is not an official Forza product.
