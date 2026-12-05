# Pose and vision

Code: `frc.spectrumLib.vision`, `frc.spectrumLib.localization`, and `frc.robot.subsystems.vision`
and `pose`.

## Camera frames

The robot does not use PhotonLib. PhotonLib's results carry far more than the pose filter and
object tracking use, so Spectrum's PhotonVision fork sends one compact, versioned binary frame per
camera frame (`VisionFrame`) on a NetworkTables raw topic.

- `VisionFrame.java` is copied word for word into the fork. Change both together and bump the
  version.
- The fork stamps the capture time on the robot's clock, so frames and swerve samples share one
  time base.
- A camera with nothing in view still sends empty frames, so silence means trouble.
- `Vision` logs each frame's raw bytes as the input, so replay decodes exactly what the robot did.
  A value that is not exactly one frame is dropped, because the decoder finds each frame's end from
  its own header.
- A dead camera drops out with an alert. The robot keeps going on odometry and the other cameras.
- Cameras and their mounts are Robot Settings.

## TagEKF

TagEKF (`TagEkf`) drives the robot's pose. Its math is FM's tested filter (2026-FM-SystemCore
`tagekf-replay-tuner` 47f14a9, tuned on the TXMAN1 replays) with the paths we do not call removed,
so port fixes to and from FM by hand. Every swerve sample predicts it from wheel travel and
odometry's heading. Every camera's tags correct it one at a time, each as a bearing and
range from its camera at the frame's capture time.

- The heading it predicts with is odometry's without the jumps of field-centric re-zeroing. A
  re-zero would otherwise read as a sudden turn.
- Swerve sample times move onto the robot clock at the IO. Frames are inserted at their time and
  later samples replayed over them, so arrival order does not matter. Frames too old or from the
  future are not used.
- A tag whose innovation fails a chi-squared gate is rejected. If tags keep failing, the covariance
  widens so the cameras can correct it. When the cameras disagree, adaptive uncertainty grows it.
- Seeding is checked: a frame gives a whole pose only if its tags are far enough apart, close
  enough, and agree with each other on heading and position. A seed also needs the next such frame
  to agree. If TagEKF keeps rejecting tags while checked frames agree on a pose far away, it
  re-seeds there.
- A sample that is not all finite numbers is dropped, and a filter whose state stops being finite
  re-seeds from a checked frame.
- Noise values are Robot Settings.

WPILib's `SwerveDrivePoseEstimator` runs beside it as a shadow on the same samples, fed each checked
multi-tag frame as one measurement. Its numbers measure that feed, not WPILib's estimator at its
best. Plain odometry is Swerve's own.

Sim cameras have no distortion, blur or occlusion, so real error will be worse than sim error. FM's
real-match replays are the reference.

## Planned: calibration drive with a tag rig

A rig of two AprilTags a known distance apart at a known height. One recorded session of driving at,
away from and across the tags, plus spins with the tags in view, calibrates nearly everything at
once, offline from the log:

- spin in place: wheel radius, gyro yaw scale and drift
- spin and drive with each camera on the tags: camera mount poses
- accelerate and brake toward the tags: camera latency
- straight drives and strafes: effective track and wheelbase, CANcoder offset trim
- speed ramps: drive kS, kV and kA
- the whole session: odometry slip noise and TagEKF noise
- fast spins and driving while spinning: rotation lookahead, steer gains, setpoint generator limits

The rig geometry is a Robot Setting, so the solver takes it as truth, and it checks each camera's
range scale apart from the field. A tool reads the log and writes proposed values into
`deploy/settings/*.json` for review. It never applies them on its own.
