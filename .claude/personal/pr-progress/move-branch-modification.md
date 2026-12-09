PR #30 (Tigul fork), plan ra-fetch-upstream / item ros-sync-fixes (replaces #26 / cram2#1163)

Plan
- Tests first: in-place move, one MoveBranchModification, replay, rollback, JSON, ORM, odometry
- MoveBranchModification + World._move_connection; move_branch uses it
- AddConnectionModification records a copy; revert and multi_sim read the live connection
- Regenerate ORM, run sdt/cramph/giskardpy/coraplex tests, format + krrood check

Done
- Branch, draft PR #30 (api-break, bug-fix, bug), item notes rewritten, #18 informed

Next
- Write the failing tests
