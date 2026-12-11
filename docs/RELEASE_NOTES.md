# Apex Studio 5.0.7 Alpha 1

**Record a reference lap. Let Apex drive it. Compare every corner.**

Apex Studio combines automated driving, live telemetry, sector analysis and lap
replay for **Forza Horizon 6 on Windows x64**. Record a reference, let Apex follow
its racing line, then examine where the driven lap gains or loses time.

This is the first public alpha. Help us test installation, car/track compatibility
and repeatable driving. Performance varies by setup; a faster or collision-free
lap is not guaranteed.

## Download the Windows installer

[![Download Installer — Windows x64](https://img.shields.io/badge/Download_Installer-Windows_x64-2ea44f?style=for-the-badge)](https://github.com/brycepeters1999/apex-studio/releases/download/v5.0.7-alpha.1/Apex-Studio-5.0.7-alpha.1-Windows-x64-Installer.zip)

| File in Assets | What it is for |
| --- | --- |
| `Apex-Studio-5.0.7-alpha.1-Windows-x64-Installer.zip` | Install and run the Windows app. Start here. |
| `SHA256SUMS.txt` | Check that your download matches the published file. |
| `Apex-Studio-5.0.7-alpha.1-Source.zip` | Source snapshot for developers; not the Windows installer. |
| `release-manifest.json` | Packaged-file hashes and runtime details. |

Extract the **entire installer ZIP**, run `Installer.bat`, and choose an empty
install folder. Setup creates a desktop shortcut. Python and app dependencies
are included, so no separate Python installation is needed. The installer is
approximately 65 MB.

App setup works offline. The optional virtual-controller driver download needs
internet access and administrator approval. Telemetry and replay can be used
without driving output. The package contains no personal reference laps,
profiles, settings or calibration data; create your own reference lap.

## What you can try

- **Automatic driving:** reference-based steering and speed control, with traction control and reference-derived shifting.
- **Live map and overlay:** watch the car, inputs, line error and sector progress.
- **Lap comparison:** compare actual paths, speeds and controls against the reference.
- **Detailed replay:** zoom into a mini-sector, slow playback, pause and step frame by frame.
- **Sector analysis:** inspect entry/minimum/exit speed, acceleration, deceleration, lateral g and line deviation.
- **Racing line tools:** adjust the line and inspect collision/checkpoint markers.
- **Optional speed trials and pedal corrections:** test changes and review timing memories and correction learning.

The app includes an **Info** tab with the full user guide. Driving logic was
unchanged by the Info/documentation release work.

## Your first complete lap

1. Enable Forza Data Out to **`127.0.0.1:7777`** and use the same port in Apex.
2. For automatic driving, use **manual transmission without clutch**. Keep **in-game ABS on** for the current driving strategy.
3. Start with the same car, build, tune and assists for both the reference and the Apex run.
4. Press **F9** to start reference recording. Complete a clean lap, then press **F9** again to stop.
5. Use **Change Track** to select the completed reference. Follow steering-calibration instructions if needed.
6. Start with **Speed trials OFF**. Press **F8** to engage Apex and watch the first run.
7. Press **F8** to disengage, then open **Lap history and comparison** to inspect the result.

Physical steering, throttle or brake input can take over. Controller menu buttons
do not disengage automatic driving. **F7** toggles the map overlay; **F6** toggles
steering calibration. During paused replay, **Left / Right** steps through frames.

See the [current setup guide and troubleshooting](https://github.com/brycepeters1999/apex-studio#get-your-first-lap-running)
for more detail. Source users should follow the current README for source-install
and CI setup corrections made after the initial alpha source snapshot.

## Help improve the alpha

**Tell us whether you could install it, receive telemetry and complete a lap.**

- [Share a successful or unsuccessful compatibility test](https://github.com/brycepeters1999/apex-studio/issues/new?template=compatibility_report.md).
- [Report a reproducible bug](https://github.com/brycepeters1999/apex-studio/issues/new?template=bug_report.md).

Include app/game version, car and PI/class, drivetrain, track, assists, reference
source and learning/trial switches. Tune and installed parts can matter even if
car ID and PI match. Review logs and screenshots before sharing them; omit private
paths, names and unrelated recordings. A small, reproducible example is most useful.

## Validation and known limitations

- The installer passed a fresh isolated installation, runtime and desktop-shortcut check. Automated tests cover calculations and UI/tooling behaviour; they do not prove game performance.
- The controls are designed to transfer across cars and tracks. Broad independent compatibility testing is still needed.
- Crashes, missed checkpoints, timing errors and controller problems remain possible. Car build/tune identification is limited by available telemetry.
- Apex's installer is unsigned. Checksums verify file integrity, not the absence of every possible defect or security issue.
- Virtual-controller output depends on the retired third-party **ViGEmBus** driver.
- Windows ARM64 and non-Windows packages are not supplied.
- Named **Save learning** values do not yet include the separate pedal-correction map.
- Unsaved history is temporary. A new session keeps the five most recent completed sessions plus the active session; export logs you want to preserve before they expire.

## License

The existing **PolyForm Noncommercial** terms and third-party attribution are
preserved. See [LICENSE](https://github.com/brycepeters1999/apex-studio/blob/main/LICENSE)
and [NOTICE](https://github.com/brycepeters1999/apex-studio/blob/main/NOTICE).
Apex Studio is an independent project and is not an official Forza product.
