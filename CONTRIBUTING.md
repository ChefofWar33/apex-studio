# Contributing

Run the test suite and release audit before proposing a change. Add synthetic
fixtures instead of private telemetry. Keep steering, traction, braking, and
shifting responsibilities clear. Make decisions from telemetry and reference
geometry; do not hardcode car IDs, track names, corners, or world coordinates.

Do not commit runtime data, credentials, personal paths, compiled dependencies,
recordings, generated reports, or installer binaries. Keep user-guide edits in
`apex_ai/info.py`, then run `python tools/export_guide.py`.

Preserve upstream notices and the existing noncommercial license terms. Do not
introduce an incompatible license or relabel this project as unrestricted
commercial software. Describe the behavior changed and the validation performed.
