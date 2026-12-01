## Plan
- LidarReading.root_P_hit_points and distances_to_segment, with tests in test_lidar.
- LidarSource.has_reading (simulated, subscribed), SimulatedLidarSource ignores its own robot.
- LidarVisualizationMarkerPublisher with a ROS test.
- Separate bug-fix PR: laser scan converter maps out-of-range and NaN to inf.

## Done
- Branch lidar-readings off main, draft PR Tigul#23.

## Next
- Port the readings and sources tests-first, then the marker publisher, then the bug-fix PR.
