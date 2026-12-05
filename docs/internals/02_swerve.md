# Swerve

Our own swerve on plain Phoenix 6 Pro devices, never CTRE's swerve API. Code:
`frc.spectrumLib.swerve` (reusable) and `frc.robot.subsystems.swerve` (this robot). Names follow
WPILib and Phoenix (`optimize`, `cosineScale`, `TorqueCurrentFOC`).

## Control

- Each module's loops run on the motors. Setpoints go out once per swerve cycle.
- Steer is a position loop on the fused CANcoder. Drive is a torque-current velocity loop with a
  torque feedforward from per-wheel forces. The steer output type is a Robot Setting.
- The swerve thread reads latency-compensated signals and turns the latest `DriveRequest` into
  module targets with that fresh reading, so field-relative rotation uses the live gyro.
- The setpoint generator moves the chassis toward the request only as far as every wheel's
  acceleration allows, and a wheel speeding up is also held to what its motor can give at its speed
  and the battery voltage (`DriveMotorLimit`). The plan is then one the motors can follow, so the
  wheels stay on their setpoints near top speed and on a sagging battery.
- The drive slip current is both the stator limit and the peak torque current. It comes from the
  robot's weight and tire friction (Robot Settings), so traction is configuration, not a guess.
- `Swerve.limitDrive` lowers speed and acceleration limits for one cycle and can never raise them.
  Callers ask every loop they need it.

## Device reboots

A rebooted TalonFX reports rotor rotations until it is configured again, and a rebooted Pigeon
restarts its yaw at zero. Any reading that moves farther than the robot can in one sample is stale
for that sample (`SampleGuard`). Odometry re-primes that module, and heading comes from the wheels
for that sample.

**Never reset a device's own position or yaw.** Driver seeding and vision move offsets and the
estimator only, so a reboot jump can always be told from a real move.

## Degraded modes

A fault degrades only its own module. Each module has a mode from logged health (`ModuleMode`):
NORMAL drives and steers, STEER_ONLY keeps steering a wheel whose drive is out, and COAST lets a
module roll free while the others carry the robot.

How each motor is commanded is a separate decision (`ModuleCommands`). A motor that sends no status
frames may still be alive and listening, so if its config is known it keeps getting its real
command at a slow rate instead of the loop rate. A motor coasts only when its command could do harm:
a drive whose invert is unknown, or a wheel whose angle is unknown.

- **Recovery is automatic.** A device counts as connected as soon as its frames arrive. A reboot
  marks its config and signal rates to be redone, and failed applies retry on `PhoenixBackground`
  until they succeed.
- **Late signals never stop the drivetrain.** A stale module is planned from its last target.
- **Wheels that cannot push** are left out of the speed limit, the acceleration limit and the
  wheel-force feedforward. A path follower's force goes to the wheels that can push
  (`SwerveMath.distributeWrench`), with the same totals.
- **A fused-sensor fault** (steer rotor and CANcoder disagree) keeps the module driving, because the
  fault does not say which one is wrong. Phoenix re-syncs to the CANcoder, which is right after a
  gear or belt skip because it sits on the module shaft.
- **Odometry stays strict.** It uses a module only when it is NORMAL, its CANcoder is fused and
  readable, and its sample is fresh.

The one exception to "Finish the match": if swerve cycles keep throwing (a bug in our code), the
motors hold the last setpoint briefly, then go neutral, because no command can be computed.

### Next

- Which sensor is wrong. If the CANcoder is bad (magnet health, jumping readings, or the slip
  residual disagrees with the robot's motion while the rotor angle agrees), switch that steer motor
  to rotor-only feedback with the last good angle as its offset, applied on `PhoenixBackground`. If
  the rotor is bad (a skip), stay fused. Decide from logged inputs so replay agrees.
- After testing on the robot: plan chassis motion around a fixed wheel instead of letting it scrub,
  account for its drag, and find a lost steer angle by driving the other three and watching drive
  current and slip.

## Heading

Field-relative driving follows the alliance (operator forward), and Back sets it. With the Pigeon
down, field-relative uses the wheel heading.

A code restart mid-match keeps field-centric (`FieldHeading`, `HeadingMemory`). The gyro keeps its
yaw while the code is down, so the offset between yaw and field heading is saved to `/dev/shm`,
which is memory and is gone after a power cycle. It is put back at boot only if it is recent on the
monotonic clock, its checksum is right, and the gyro has not turned too far since, because a gyro
that lost power starts near zero. Until the first enable the robot is taken to face away from its
own driver. The last alliance seen is kept, so a Driver Station dropout cannot flip a red driver's
sticks.

Planned heading sources, each logged and compared every loop: the SystemCore IMU (a USB gyro on this
robot) and the vision heading from TagEKF.

## Still to prove on the robot

CAN bus load at the swerve rate on SystemCore's bus, whether Phoenix's clock matches WPILib's on
SystemCore, and the four CANcoder magnet offsets.
