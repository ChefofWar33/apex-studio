# Validation

The portable tests use synthetic fixtures and temporary directories. They do
not depend on personal laps, profiles, absolute developer paths, Forza, or a
virtual controller driver. They do not send driving commands.

```powershell
python -m pip install --only-binary=:all: -r requirements-test.txt
python -m unittest discover -s tests -v
python tools\export_guide.py --check
python tools\audit_release.py . --kind source
```

Tests cover reference-speed lead direction, start/finish continuity, cached
planning arrays, local collision backoff, clean-pass retries, unsafe historical
restores, baseline changes, pedal feedback, slip relief, signed speed-error
summaries, release privacy checks, and the Info text. The Windows UI test checks read-only text and
windowed layout. Pure arithmetic tests do not prove lap-time gains or wall
clearance in the game.

## Manual alpha tests

Test a clean installation with a new data directory. Record a matching-car
reference. Check engagement, disengagement, manual takeover, pause recovery,
recording, overlay, replay, and application shutdown. Try both a slower car and
a faster car, then more than one track.

During collision recovery, verify that the affected mini reduces speed, a
historical winner cannot cancel the reduction, and three clean local passes
precede the small retry. Confirm that unrelated clean minis can still learn.

Do not attach private recordings to public issues without reviewing them.
