# 5.0.7-alpha.1

Initial prepared public alpha; publication is not automatic.

## Included

- Current steering, reference-derived shifting, traction control, predictive
  pedal feedback, 50 ms reference-speed lead, maps, replay, and speed trials.
- Collision recovery that removes the previous unsafe rollback oscillation,
  caps neighboring interpolation, and preserves recovery across baseline changes.
- An Info tab and matching Simplified Technical English user guide.
- Pinned dependencies, portable regression tests, Windows CI, release privacy
  checks, a clean source export, and rebuilt offline Windows setup.

## Known limitations

- This alpha does not guarantee collision-free or faster-than-reference laps.
- Vehicle build/tune identification is limited to the available telemetry.
- Pedal correction learning operates separately from speed trials. There is no
  new acceleration/braking response-learning model or neural training.
- Named vehicle saves do not yet contain the separate pedal-correction map.
- The virtual controller depends on the retired third-party ViGEmBus driver.
- ARM64 and non-Windows desktop distributions are not packaged.
- Historical timing/promotion behavior needs broader independent testing.
- No personal reference lap is supplied. Record your own reference.
- Installer ZIPs are checksum-verified archives, not a signed Apex executable installer.

Driving logic is unchanged by the Info/documentation release work.
