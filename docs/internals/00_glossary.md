# Glossary

Shared words in this repo. Code is the source of truth for what each thing does; this page only fixes
the names.

- **Asker**: whoever asks a subsystem for a wanted state this loop (a command, an OpMode step, a
  binding). See `WantedState`.
- **COAST, NORMAL, STEER_ONLY**: the module modes. What one swerve module can still do with the
  devices that work. See `ModuleMode`.
- **Current state**: what a subsystem is doing now. It can lag the wanted state.
- **Desktop sim**: the robot program running on a laptop with SpectrumSim on the classpath.
- **Finish the match**: the rule that a fault degrades only its own part and the robot keeps driving.
  See [AGENTS.md](../../AGENTS.md#1-finish-the-match).
- **FM**: Spectrum's 2026 robot, converted to run on SystemCore. Its code and match logs are the
  reference this repo tunes against.
- **Hard stop**: a value that can break hardware or hurt someone when wrong: CAN IDs and bus,
  inversions, encoder offsets, current and soft limits, gear ratios, brake/coast, zero positions.
- **Limp**: driving straight from the sticks, robot-relative, when the wanted-state step throws.
  See `Swerve.applyLimp`.
- **Logged input**: a value AdvantageKit records and feeds back in replay. Logic reads only these.
- **Loop stage**: one step of the main loop, or one optional part of boot, wrapped so a throw is
  counted and the loop goes on. See `LoopStage`.
- **Module trust**: which modules odometry uses this sample. See `ModuleTrust`.
- **OpMode**: what the Driver Station can pick: an auto, a teleop or a utility mode.
- **Operator forward**: the field heading that points away from our driver: 0 on blue, pi on red.
- **Replay**: running the robot code on a recorded log's inputs to get the same outputs.
- **Robot Setting**: a value tuned on the robot that survives deploys. Every calibration is one.
  See `frc.spectrumLib.robotsettings`.
- **Seed**: the first pose TagEKF takes from a checked camera frame. A re-seed replaces a lost one.
- **Shadow**: an estimator that runs and logs beside the one that drives, for comparison only.
- **Sim script**: a scripted drive for the desktop sim, picked with `MINISWERVE_SIM_SCRIPT`. See
  `SimScripts`.
- **SpectrumSim**: our desktop simulation library in `SpectrumSim/`. It never ships to the robot.
- **spectrumLib**: reusable code in `frc.spectrumLib`. It will move to its own repo.
- **SystemCore**: FIRST's 2027 robot controller. MiniSwerve runs its image on a Raspberry Pi.
- **TagEKF**: the pose filter that drives the robot. See `TagEkf`.
- **TXMAN1**: the event whose FM match logs are our reference data.
- **Wanted state**: what an asker wants a subsystem to do. See `WantedState`.
