# Plan: ideas from other teams' code

Decided after reading the reports in Other Team's Code Collection (`analysis/`). In order of when:

- **Drive to pose and auto steps that check sensors** (254, 1678, 2910, 6328): with the auto setup.
  Each step has a success check, a timeout and a fallback (retry, skip, re-localize).
- **Collision and stall detection on paths** (1678 speed check, 3256 pause with hysteresis, 6328
  `BeachedUtil`): with the auto and pathfinding work. Commanded vs measured speed, odometry slip,
  Pigeon pitch/roll. Pause the path or replan, and raise odometry noise in TagEKF while slipping.
- **Rejecting tags after fast spins** (254 rejects single tags if yaw rate passed 5 rad/s in the
  last 0.3 s): our exposure and latency are short, so the window and rate come from testing on the
  robot, not 254's numbers. It may not be needed at all.
- **Pit self-test in test mode** (6328, 2046, 2910): spin each module and check direction, speed
  and current; CANcoder against rotor; gyro drift at rest; frames from every camera. Pass/fail as
  logged inputs and alerts, so inversions and offsets are caught before a match.
- **Game-piece pickup** (6328, 1678), once object detection exists: a tracker per piece, re-rank
  with hysteresis, ban a spot after a failed pickup, success from the intake sensor.
- **Sim sweeps**, after the above: run the sim scripts headless many times with random seeds,
  camera dropouts and defenders; report pose error and auto success rate as regression numbers.

Not doing: a physical coast/brake switch (2910); `CoastOnDisable` covers it.
