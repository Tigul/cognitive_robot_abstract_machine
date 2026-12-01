## Plan
- LidarReading.root_P_hit_points and distances_to_segment; LidarSource.has_reading; simulated lidar ignores its own robot; LidarVisualizationMarkerPublisher (Tigul#23).
- The converter's out-of-range -> inf bug fix lives in Tigul#24.

## Done
- Ported at ef00b612f7, made AGENTS.md-conformant (kw_only, keyword-only lidar, _robot None outside a world).
- test_sensors, test_robots, lidar ROS tests pass.

## Next
- Fork review, then promote to cram2 (new-feature, api-break).
