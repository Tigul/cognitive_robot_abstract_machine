## Plan
- Bug fix and api-break Tigul#26 / cram2#1163: OdometrySynchronizer takes the base body (base replaces connection) and writes into the drive the base has now, after move_branch replaced it. Item ros-sync-fixes of ra-fetch-upstream.

## Done
- f8c2893413: first fix (looked the drive up through the stale connection's child).
- 2026-12-08, 3bf7d78ccb: after ichumuh's review on cram2#1163, base field plus BaseWithoutDriveError; callers in robot_parts and giskardpy migrated. test_input_synchronization (45), test_robot_input_sources, giskardpy test_robot_interface_config pass; krrood check clean. Tigul#26 description and api-break label updated.
- Opened cram2#1166: move_branch replaces the connection instead of moving it (in-place move breaks history replay, reproduced).

## Next
- With the user's OK: update cram2#1163's description and labels (api-break), reply on ichumuh's thread.
- Discuss the api-break with the semantic digital twin and giskardpy code owners.
