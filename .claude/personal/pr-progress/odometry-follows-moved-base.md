## Plan
- Bug fix Tigul#26 (bug, bug-fix): OdometrySynchronizer writes into the base's current drive after move_branch recreated it (from 842537a83f). Item ros-sync-fixes of ra-fetch-upstream.

## Done
- 2026-12-08: split the item (ignore-state-of-removed-dofs new; untrack() to ra-fetch-demos), comment on tracking issue 18. Branch and draft PR opened.

## Next
- Failing tests in test_input_synchronization (base under a cabin; base moves with the cabin), then the fix.
- Format hook, krrood check, run test_input_synchronization.
