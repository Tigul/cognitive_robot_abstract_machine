PR #30 (Tigul fork), plan ra-fetch-upstream / item ros-sync-fixes (replaces #26 / cram2#1163)

Plan
- Run cramph test_statechart, giskardpy test_motion_statechart, coraplex move_branch callers
- Update the PR description to the final design (live connection + placement, odometry frame)

Done
- MoveBranchModification + World._move_connection; move_branch moves the connection (1604c9a9fc)
- AddConnectionModification keeps the live connection + original parent/offset; JSON as added
- OdometrySynchronizer writes relative to the drive frame
- sdt test_worlds, test_ros, test_connections, test_orm, test_robots, adapters, annotations green

Next
- Other packages' tests; PR description; remind developer of code owners for api-break
