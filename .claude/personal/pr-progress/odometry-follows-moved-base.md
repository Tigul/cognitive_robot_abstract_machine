## Plan
- Bug fix Tigul#26 (bug, bug-fix): OdometrySynchronizer writes into the base's current drive after move_branch recreated it (from 842537a83f). Item ros-sync-fixes of ra-fetch-upstream.

## Done
- 2026-12-08: split the item (ignore-state-of-removed-dofs new; untrack() to ra-fetch-demos), comment on tracking issue 18.
- f8c2893413: fix and two tests (failed before). test_input_synchronization, test_robot_input_sources, giskardpy test_robot_interface_config pass; krrood check clean.

## Next
- User review on the fork, then promotion to cram2 with /stacked-pr-maintenance.
