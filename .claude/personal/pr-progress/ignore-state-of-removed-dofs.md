## Plan
- Bug fix Tigul#27 (bug, bug-fix): WorldSynchronizer drops received positions of degrees of freedom its world removed and applies the rest (from 06cd329f7d). Item ignore-state-of-removed-dofs of ra-fetch-upstream, split off ros-sync-fixes (Tigul#26).

## Done
- 2026-12-08, 1fc4bf1802: fix in apply_message plus WorldStateUpdate.exclude_degrees_of_freedom; two tests (removed one ignored, failed before; never-held one still rejected). test_ros (361 passed), giskardpy test_world_updates, krrood_synchronization_test pass; krrood check clean.

## Next
- User review on the fork, then promotion to cram2 with /stacked-pr-maintenance.
- Open: re-adding a removed degree of freedom does not work on main (left out of the state); this fix keeps ignoring a re-added id.
