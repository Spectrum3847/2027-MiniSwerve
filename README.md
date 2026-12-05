# 2027-MiniSwerve

Spectrum 3847's mini swerve training robot. It is also where we build and test the code for our 2027
competition robot before it moves there.

| | |
|---|---|
| Controller | SystemCore image on a Raspberry Pi |
| WPILib | `2027.0.0-alpha-8`, Java 25 |
| Logging and replay | Spectrum's AdvantageKit fork |
| Motors and sensors | Phoenix 6 Pro: 8 Falcon 500, 4 CANcoder, Pigeon 2 |
| Drive | 4 SDS MK4i L2, our own swerve code (not CTRE's swerve API) |
| Vision | 2 USB cameras on Spectrum's PhotonVision fork |

## Get started

1. Install the WPILib 2027 alpha. It comes with Java 25 and VS Code.
2. Clone this repo and open it in WPILib's VS Code.
3. Build it. This formats the code, compiles it and runs the tests:

   ```bash
   ./gradlew build
   ```

4. Turn on the pre-push check, so a push only goes out if it would pass CI:

   ```bash
   git config core.hooksPath .githooks
   ```

## Run the simulator

You don't need the robot to try the code. The simulator models the drivetrain, the motors, the
cameras and the field.

```bash
./gradlew run                                       # simulator with its window
./gradlew run -PnoSimGui                            # no window; writes a log to logs/
MINISWERVE_SIM_SCRIPT=drive ./gradlew run -PnoSimGui  # a scripted drive
```

In VS Code, "Simulate Robot Code" does the same as `./gradlew run`. Open the log in AdvantageScope
to see what the robot did. The scripted drives are in `src/main/java/frc/robot/SimScripts.java`, and
the simulator's options (field, start position, other robots, speed) are at the top of
`SpectrumSim/src/main/java/frc/spectrumSim/SpectrumDesktopSim.java`.

## Replay a log

Replay runs the code again on a recorded log, so you can test a change against a real match:

```bash
AKIT_LOG_PATH=logs/<log>.wpilog MINISWERVE_REPLAY=1 ./gradlew run -PnoSimGui
```

Always give the log path. Without it, AdvantageKit picks the newest log, which may be a replay
output.

## Deploy to the robot

With your computer on the robot's network, run `./gradlew deploy`. The new code can move the robot
as soon as it is enabled, so be ready to disable it.

## Make a change

1. Make a branch and open a pull request into `main`. CI checks every pull request.
2. Run `tools/check.sh` before you push. It runs the same checks as CI, except the simulator
   scripts (`tools/sim_check.sh`), which take a few minutes. Run those too if you changed how the
   robot drives.
3. Fill in the pull request template: why, what changed, any hard stop it changes, and how you
   tested it on the simulator, with a replay or on the robot.

The rules we work by, and the hazards to avoid, are in [AGENTS.md](AGENTS.md). How each part works
and why is in [docs/internals](docs/internals/00_glossary.md).
