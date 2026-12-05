# Simulation

SpectrumSim (`SpectrumSim/`, package `frc.spectrumSim`) is our desktop simulation: physics, a
TalonFX control-loop model, cameras, the field, and one repeatable clock. It never ships to the
robot. In this repo it is the Gradle source set `sim`. It is its own folder so it can move to its
own repo once its interfaces settle.

## One clock

Phoenix's simulator runs each motor's control loop on the wall clock, so two runs of one script
never matched. The desktop sim runs on one clock instead (`SimClock`). It pauses WPILib's sim time
and steps it in fixed ticks: physics and motor models, then WPILib's clock (which runs the main loop
when it is due and waits for it), then the swerve thread. Nothing advances while any of them is
working, so a busy computer does not change the result. Two runs of a script give identical logs,
and replay of a sim log matches it.

- `TalonFXModel` runs a TalonFX's control loop from the same `TalonFXConfiguration` and control
  requests the robot sends. A request the model does not know coasts that motor and warns once.
  To add one: a branch in `setControl`, a test in `TalonFXModelTest`, and a case in
  `./gradlew talonCrosscheck` if Phoenix's simulator can be compared.
- `SPECTRUM_SIM_DEVICES=phoenix` runs the drivetrain on Phoenix's simulator instead. It is on the
  wall clock and does not repeat.

## Physics

The robot's physical description (weight, tire friction, center-of-gravity height, bumper size) is
Robot Settings, shared by the sim and the real robot.

- `SwervePhysicsSim` treats the robot as one rigid body. Each wheel spins on its own and is tied to
  the ground only by the tire, through a grip curve of slip speed in one friction circle. So wheels
  spin when the motor gives more than the tire holds, a coasting wheel rolls along, a misaligned
  wheel scrubs, and a robot pushed past its tires slides where wheel odometry cannot see it.
- Wheel loads follow the robot's acceleration (`WheelLoads`). The chassis is quasi-static and does
  not tilt from load, so a lifted wheel means the robot is starting to tip but the tip is not
  modeled.
- The field is a data file (`SpectrumSim/src/main/resources/fields/`). A new game is a new file, not
  new code. `TerrainContact` fits a plane through the floor under the wheels for height, roll and
  pitch. Each wheel rolls the floor's length, so encoders over-count across a bump as on a real
  robot.
- Bumpers are boxes pushed out of walls, field elements and other robots with contact impulses.
  The tires keep pushing, so a robot driven into a wall stops and scrubs as on a field.
- Sim samples are stamped when read, on the robot clock the cameras use. Loop-start stamps would
  give every sample in a loop one time and triple the sim's odometry error.

## Faults

Phoenix's simulator cannot disconnect one device, so `SimFaults` does it in our code: unplugged
(power and data lost, reboots when plugged back in), unheard (frames lost, still obeys), failed
config applies, and reboots. `PhoenixDeviceSet`, the IO and the physics all read it. Sim scripts can
also make loop stages throw, end the swerve thread, unplug the controller, and drop the Driver
Station.

Scripted driving imitates a person (`SimDriver`): sticks take time to move, pushes are a little off,
sticks rest off center, and everything reaches the robot late. Runs are seeded, so they repeat.
`MINISWERVE_SIM_DRIVER=perfect` turns it off.

## Checked against real robots

`tools/fm_extract.py`, `./gradlew simReplay` and `tools/sim_vs_real.py` drive a real match's
commands through the sim configured as that robot and score the gaps. `tools/fit_sim.py`,
`tools/fit_timing.py` and `tools/battery_fit.py` fit sim parameters from real logs. The fitted values
and their sources are in the code next to each value.

These fits are weak: only a small share of match time is free driving, because defense, game
pieces and walls are not in the sim. A scripted characterization drive on MiniSwerve (sprints,
spins, steer steps on open carpet) is the data that settles mass, inertia and latency.

Voltage steer is an open question. Phoenix's simulator overshoots a 90 deg step with CTRE's MK4i
defaults and our model does not. Spectrum's 2023 and 2024 robots match the model, but neither ran
CTRE's PositionVoltage tune, so MiniSwerve's own first steer steps will answer it.
