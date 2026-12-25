# Rule 13: Performance Optimization
- Maintain four profiles: `dev_1` (1 robot), `standard_5` (5 robots), `scale_10` (10 robots), `stress_20` (20 robots), plus headless mode by default.
- Never open per-robot RViz instances or multiple Gazebo GUIs by default.
- Never distort kinematics or disable safety mechanisms to boost FPS/RTF.
- Strictly separate Gazebo Harmonic physics metrics from lightweight kinematic simulation metrics.
