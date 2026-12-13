Day X: Built 2D diff-drive Pure Pursuit simulator from scratch (offline, no AI).
- Kinematics, world→robot transform, lookahead, curvature, clamping, CSV logging.
- Refactored inlined controller into pure_pursuit_step() returning WheelCommands.
- Hit closed-path termination bug: start==goal fired at t=0. Fixed with lap-count +
  proximity check (Nav2 progress+goal checker pattern). Final: 44.41 s, 4441 steps,
  pose (0.07, 0.06), 11% overhead vs straight-line due to corner slowdown.
- Learned: const-correctness catches contract violations; pure functions are testable;
  Pure Pursuit lookahead trades tracking accuracy for smoothness.