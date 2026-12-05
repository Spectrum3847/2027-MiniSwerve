# Architecture

How the parts fit together and why. `Robot` is the source for boot order and loop order.

## Threads

- **Main loop.** Settings, logging, wanted states and commands. It is the only thread that logs.
- **Swerve thread.** Reads the swerve devices, turns the latest drive request into module targets
  and queues a sample, at a fixed rate set by a Robot Setting. It writes samples into preallocated
  ring buffers; the main loop drains them into logged inputs, and replay feeds the same inputs back.
- **Settings writer.** Saves Robot Settings to disk on demand, off the main loop.
- **`PhoenixBackground`.** The one thread for blocking Phoenix calls after boot.
- **Sim clock** (desktop sim only). Steps physics, the main loop and the swerve thread in turn. See
  [06_simulation.md](06_simulation.md).

## Main loop order

Inputs first, then pose, then decisions, then outputs. Each step reads what the steps before it
logged in the same loop. OpModes run before the command scheduler, and the swerve resolves its
wanted state after both, so a request takes effect on the loop it was made.

## Replay

Replay is strict. Anything that changes behavior is a logged input, calibration included. Logs
carry the git SHA, branch and dirty flag. Logic that reads a device or an output directly diverges
on replay, which is a bug even if the robot drives.

## When our own code fails

Device faults degrade one part ([02_swerve.md](02_swerve.md)). Our own bugs are held the same way:

- Every main-loop step is a `LoopStage`. A throw (errors included) is counted, alerted and printed
  once per distinct fault, and the rest of the loop runs. If the wanted-state step throws, the
  robot drives limp.
- Boot makes the parts the robot can drive without into stages too. One that throws is left out
  with an alert. The drivetrain is the one part with no fallback.
- The swerve thread catches everything a cycle throws. The main loop watches its cycle count and
  starts it again if it has ended.
- The swerve thread obeys a request only for a short time without the main loop renewing it, then
  ramps to a stop. A stalled main loop must not leave the robot driving its last stick command.
- A request that is not finite is dropped and the setpoint generator restarts from the measured
  wheels. One NaN would otherwise stay in the generator until the next neutral.
- A disabled robot's request is neutral, so the setpoint generator follows the real wheels and
  enabling with a stick pushed ramps up from rest.
- The log folder is test-written at boot. Logging falls back from the USB stick to the robot's
  storage with an alert.

`tools/sim_check.sh` plays sim scripts that inject these faults and checks that the true robot kept
moving. CI runs it on every pull request, so "Finish the match" is a test.

## Code boundaries

- `frc.robot` is this robot. `frc.spectrumLib` is reusable and never imports `frc.robot`.
- SpectrumSim (`SpectrumSim/`, package `frc.spectrumSim`) may use both. Robot code and spectrumLib
  reach it only through `frc.spectrumLib.framework.DesktopSim`, found at runtime, so the deploy jar
  has no simulation code. The build enforces this.
- One subsystem is one folder: `Thing` (wanted states and logic), `ThingIO` (hardware interface),
  `ThingIOReal` and `ThingIOSim`, `ThingInputs` (logged inputs), `ThingSettings`.
