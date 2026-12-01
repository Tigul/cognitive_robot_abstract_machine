## Plan
- PassageClear (GiskardTickedNode, EndedByOwner) in giskardpy monitors/sensor_monitors.py, stacked on lidar-readings (#23, promoted to cram2).

## Done
- Ported at 56edb9fc8e with tests on main's keyword-only cramph API, plus a JSON round-trip case.
- test_sensor_monitors, test_node_json_round_trips, test_keyword_only_constructors, test_orm pass.

## Next
- Fork review; promote once #23 lands upstream.
