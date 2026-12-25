# Rule 05: TF Consistency
- Every TF edge MUST have strictly ONE publisher:
  - `map -> robot_XX/odom`: `/robot_XX/amcl` ONLY.
  - `robot_XX/odom -> robot_XX/base_footprint`: `/robot_XX/ekf_filter_node` ONLY (disable Gazebo DiffDrive TF publishing!).
  - `robot_XX/base_footprint -> robot_XX/base_link -> sensors/wheels`: `/robot_XX/robot_state_publisher` ONLY.
- Never allow simulator, EKF, and controller to publish the same `odom -> base_footprint` transform.
- Validate TF tree integrity via `scripts/validate_tf.py` after any description, localization, or bringup change.
