PR cram2#1174 (promoted from Tigul#30, closed), plan ra-fetch-upstream / item ros-sync-fixes

Plan
- Answer Luca's review (2026-12-10): 6DoF rollback, memoize, offset in connection_as_added, TF-tracked move

Done
- move_branch moves the connection, one MoveBranchModification; merged main again (f5a0723304)
- Local, uncommitted: get_parent_connection_by_child_id un-memoized (stale in one block); connection_as_added restores original offset; 6DoF moves like the others (offset, state kept) so rollback is exact; 3 tests

Next
- Developer: review the local changes, commit/push, reply to Luca + Naren threads
- Open question: TF-tracked Connection6DoF moved (TfFrameSynchronizer keys a dict by the connection, whose hash follows the parent)
