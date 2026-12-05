# Wanted states and OpModes

Code: `frc.spectrumLib.statemachine`, `frc.robot.opmodes`, `frc.robot.pilot`.

## Wanted states

Commands, OpModes and bindings ask a subsystem for a state. They never command devices.

- An ask lasts one loop, so an asker asks every loop it still wants the state.
- The newest asker wins. When it stops, the state falls back to the one before it that is still
  asking, then to the default. X-lock held during an auto, then let go, returns to the auto.
- A command that dies without cleaning up stops asking and is dropped the next loop. It cannot hold
  its state for the rest of the match.
- Commands that only ask do not require the subsystem. The wanted state settles who wins, and the
  scheduler would cancel the older asker outright.
- The subsystem picks the winner once a loop, after the OpMode and the scheduler
  (`WantedState.resolve`).

The rest of the state machine (current-state sequences, reaching the goal, timeouts with fallbacks,
the superstructure) is planned in [state-machine-plan.md](../state-machine-plan.md).

## OpModes

Everything the Driver Station can pick is a WPILib 2027 OpMode, registered in `Robot` with its
dependencies passed in. `SpectrumRobot` extends our AdvantageKit fork's `LoggedOpModeRobot`, so the
selected mode and OpMode are Driver Station inputs and replay runs the same one.

- An OpMode's per-loop work runs through `OpModeLoop`, before the scheduler and the swerve, so it
  takes effect on the same loop. WPILib's own `periodic()` runs after `robotPeriodic()`, one loop
  late.
- The pilot's sticks and buttons act only in teleop. In auto and utility the swerve holds still
  unless an OpMode asks.
- Settings an OpMode uses are read at boot, not when it is picked.
- Tuning is a build-time switch (`RunMode.TUNING_MODE`, false on main), not an OpMode, so a match
  robot can never be put into tuning from the Driver Station.
- `Drive forward` is a placeholder until the Choreo auto builder makes match autos as OpModes.
