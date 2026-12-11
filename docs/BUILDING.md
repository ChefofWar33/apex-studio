# Building the alpha

Use Windows x64 and CPython 3.12. Source dependencies are pinned in
`apex_ai/requirements.txt`. Build and test without a gamepad device or game.

## Runtime cache

Supply a separate, clean cache with these folders:

```text
runtime-cache/
  bundled-python/     # CPython 3.12 x64, including venv and Tcl/Tk
  bundled-packages/   # Exact pinned runtime packages and their license metadata
```

Use trusted Python and dependency distributions. Never point the build at a
vehicle-data directory, an existing virtual environment, or an arbitrary
application folder. The cache is not committed. The release build records file
hashes and runtime versions; it excludes bytecode, caches, and setup markers.
The supplied alpha uses Python 3.12.15, NumPy 2.5.4, SciPy 1.18.1, and vgamepad 0.2.0.

```powershell
python tools\build_release.py --runtime-root D:\runtime-cache --output dist
```

Expected output:

- `Apex-Studio-5.0.7-alpha.1-Source.zip`
- `Apex-Studio-5.0.7-alpha.1-Windows-x64-Installer.zip`
- `release-manifest.json`
- `SHA256SUMS.txt`

The manifest contains relative paths and SHA-256 hashes. It contains no builder
name, home folder, machine identity, or private source-directory path.

## Isolated install validation

Extract the installer into a temporary build directory. Use explicit isolated
data and shortcut directories. Do not let a test use an existing user's data.

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File "Support\Install Apex Studio.ps1" `
  -InstallDirectory D:\alpha-test\app `
  -DataDirectory D:\alpha-test\data `
  -ShortcutDirectory D:\alpha-test\shortcuts `
  -SkipDriverPrompt -NoLaunch
```

Check the runtime, run the tests against the installed code, and inspect the
Info page at the minimum window size. Do not install a driver or engage a game
as part of automated validation. New-user driving tests remain manual.

## Before a future publication

Run tests and privacy checks. Verify checksums and compare installer code hashes
with the source tree. Read the license and notices. Create a GitHub repository
and publish artifacts only when the owner explicitly authorizes publication.
Publishing installers remains a manual owner action. The download-link workflow
only updates the README after a release changes; it does not publish software.

## Automatic installer button

Attach the Windows installer to a draft release before publishing it. Keep the
name pattern `Apex-Studio-VERSION-Windows-x64-Installer.zip`. The workflow selects
the most recently published release with a fully uploaded matching installer,
including alpha pre-releases. It updates the button and notes/checksums link
together. Drafts, incomplete uploads, and releases without installers are skipped.

Release publication, editing, deletion, and withdrawal trigger a refresh. If you
upload assets after publishing, run **Update installer download button** from
GitHub Actions using **Run workflow**. Publishing from a draft with its assets
already attached requires no manual README edit. The workflow needs only the
temporary repository token and writes only the marked README block.
