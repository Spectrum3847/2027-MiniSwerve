# Robot Settings

Values tuned on the robot that survive deploys. Code: `frc.spectrumLib.robotsettings`.

- Settings are declared in code and resolved from layers, later layers winning: the code default,
  `deploy/settings/<group>.json`, `deploy/settings/robots/<robot>/<group>.json`, the robot-local
  folder, then live NetworkTables edits.
- Every value and the layer it came from is a logged input, so replay uses what the robot used.
- All calibration is a Robot Setting: offsets, wheel radius, camera mounts, filter noise, the
  robot's weight and tire friction. No calibration constants in code.
- Live tuning works only while disabled and off the field.
- The live-tuning transport is pluggable (`SettingTransport`), so WPILib's Tunables can replace
  NetworkTables later.

Planned: boot reconciliation between the robot's saved values and git, and Gradle tasks to fetch
the robot's saved values and apply them to git.
