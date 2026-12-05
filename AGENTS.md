# MiniSwerve

Spectrum 3847's small swerve training robot on SystemCore (a Raspberry Pi with the SystemCore
image), and the testbed for the 2027 competition code. `frc.spectrumLib` will move to its own repo.
Domain terms: [00_glossary.md](docs/internals/00_glossary.md).

## What we never compromise on

### 1. Finish the match

**The robot always keeps working with whatever still works.** A failed motor, sensor, encoder,
gyro, camera, config apply or stale signal degrades only the part it belongs to. It never disables
the drivetrain or a whole mechanism. Detect it, alert, log it, work around it (coast a dead motor,
drop a bad module from odometry, fall back to another sensor), and keep driving. "Stop everything
until it is fixed" is wrong here, because a robot that sits still loses the match. The only
whole-robot stops are the ones the Driver Station or the rules make (disabled, e-stop).

### 2. Our own swerve

**Never use CTRE's swerve API** (`SwerveDrivetrain`, `SwerveModule`, `SwerveRequest`,
`TunerConstants`, generated swerve). Our swerve is our own, on plain Phoenix 6 Pro devices.

## Four ways to hurt the robot

1. **Deploying.** Deploying moves a real robot. Never deploy unless the person asked in their own
   message, and not before the SystemCore Pi session has said the Pi is ready.
2. **Changing a hard stop.** Hard stops are CAN IDs and bus, inversions, encoder offsets, current
   limits, soft limits, gear ratios, brake/coast and zero positions. Before changing one, state
   "this changes X from A to B; failure mode is Z" and wait for "confirm" unless the task asked for
   it. Put the statement in the PR.
3. **Blocking a loop.** No blocking Phoenix calls (`apply`, `refresh`, `setPosition`,
   `setUpdateFrequency`) on the main loop or the swerve thread after boot. Queue them on
   `PhoenixBackground`. Boot-time config may block.
4. **Breaking replay.** Logic reads logged inputs only, never outputs or devices directly. Logger is
   main-thread only, so queue data from other threads and log it on the main loop.

## Hit every part

Before calling work done, check each of these:

- **IO layers.** Real, sim and replay (`ThingIOReal`, `ThingIOSim`, `NONE`) all handle the change.
- **Faults.** Say what happens when the device or input fails: an alert, a log entry, and a
  fallback that keeps the rest driving. Never act on a device's readings while its `connected`
  input is false. Every wait that gates an action has a timeout or a driver override.
- **Settings.** All calibration is a Robot Setting, never a constant in code.
- **Logging.** Log every input, every wanted and actual state, and every rejection with its reason.
  Give a logged number's units in its key or in a few words beside it.
- **Time.** Elapsed wall time (init timeouts, CAN budgets) uses `System.nanoTime`, not the robot
  clock.
- **Docs.** Fix any doc in `docs/internals/` the change makes wrong.

## Build and verify

- Java 25 from the WPILib 2027 install. `./gradlew build` formats (Spotless), compiles and tests.
- `./gradlew run -PnoSimGui` runs the sim headless and writes `logs/*.wpilog`.
- Replay: `AKIT_LOG_PATH=logs/<log>.wpilog MINISWERVE_REPLAY=1 ./gradlew run -PnoSimGui`. Always set
  the path. Without it AdvantageKit picks the newest log, which may be a `_replay` output.
- Never push anything that fails CI. `tools/check.sh` runs CI's checks except the sim scripts, and
  `tools/lint_rules.py` holds the rules a machine can check. Run `tools/sim_check.sh` (a few
  minutes) after touching the drive path.
- Compiling is not verification. A behavior change needs a sim run, a replay comparison or a bench
  test.
- WPILib is 2027 alpha (`org.wpilib.*`). Don't guess 2026 names. Check the jars (`javap`) or this
  code. Don't trust WPILib's way by default either, because there is often a better one.
- Never edit `BuildConstants.java` (generated). Change `vendordeps/*.json` only when asked.

## Pull requests

- Work goes on a branch and merges by PR into `main`. CI runs only on those PRs.
- One feature per PR. Commit messages: a short subject, then why.
- Fill in every section of `.github/pull_request_template.md` in the PR body.

## Documentation

The code is the source of truth. A class header says in a line or two what the class is for.
`docs/internals/` holds only decisions and their reasons, constraints that span parts, and traps
that are hard to find in the source. Never list files, settings, log keys, constants or measured
numbers in docs, because they drift. When a decision changes, rewrite the text rather than append.
Plans for unbuilt work are `docs/*-plan.md`.

## Where code lives

- `src/main/java/frc/robot`: this robot. `Robot` owns subsystems as fields, sets boot and loop order,
  and passes dependencies through constructors. `config/Hardware` holds the hard stops.
- `src/main/java/frc/spectrumLib`: reusable code.
- `SpectrumSim/` (`frc.spectrumSim`): desktop simulation. Robot code reaches it only through
  `frc.spectrumLib.framework.DesktopSim`, so the deploy jar has none of it.
- `tools/`: check scripts and log analysis. Each script's header says how to run it.

| Area | Read first |
|---|---|
| Threads, loop order, replay | [01_architecture.md](docs/internals/01_architecture.md) |
| Swerve control, degraded modes, heading | [02_swerve.md](docs/internals/02_swerve.md) |
| Camera frames and TagEKF | [03_pose-and-vision.md](docs/internals/03_pose-and-vision.md) |
| Wanted states and OpModes | [04_states-and-opmodes.md](docs/internals/04_states-and-opmodes.md), [state-machine-plan.md](docs/state-machine-plan.md) |
| Robot Settings | [05_settings.md](docs/internals/05_settings.md) |
| SpectrumSim | [06_simulation.md](docs/internals/06_simulation.md) |
| Battery tags and LEDs | [07_devices.md](docs/internals/07_devices.md) |
| WPILib 2027 choices | [08_wpilib-2027.md](docs/internals/08_wpilib-2027.md) |
| Ideas from other teams | [other-teams-plan.md](docs/other-teams-plan.md) |

## Taste

- No static subsystem globals.
- One subsystem is one folder: `Thing` (wanted states and logic), `ThingIO`, `ThingIOReal`,
  `ThingIOSim`, `ThingInputs` (logged inputs), `ThingSettings`.
- One job per file. Split by job, never to hit a line count.
- No allocation in per-loop paths where it can be avoided, above all at 250 Hz.
- Keep comments short, and prefer none when the code is clear. A comment explains a non-obvious
  why. It never restates the code, narrates old behavior, or acts as documentation or a change log.
- Build what the robot needs now. Delete code nobody calls.
