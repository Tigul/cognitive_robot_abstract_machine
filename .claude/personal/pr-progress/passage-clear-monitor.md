## Plan
- PassageClear (GiskardTickedNode, EndedByOwner) in giskardpy monitors/sensor_monitors.py. Draft cram2#1148 against cram2 main (label new-feature); fork review was Tigul#25.

## Done
- 2026-12-04: merged cram2/main as 08df1bc468 (conflict in test_node_json_round_trips; Point3 -> Point3Dimensional, keyword get_semantic_annotations_by_type). test_sensor_monitors, test_node_json_round_trips, test_lidar (175), test_keyword_only_constructors, test_orm pass; krrood check clean.
- Measured on_tick (user's review question on Tigul#25): 87 ms static / 111 ms moving on PR2 base lidar in apartment; 74 ms of it RayTracer.ray_test rebuilding the Trimesh/Embree BVH every call; monitor itself 0.1 ms. In the cram2#1148 description; reply on Tigul#25 thread (left open, asks whether to track a RayTracer fix). Benchmark only in scratchpad, not committed.

## Next
- User answers whether to track the RayTracer speed-up (keep mesh until scene changes, leave the lidar's robot out) as a separate semantic digital twin item.
- Upstream review of cram2#1148.
