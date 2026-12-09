PR #30 (Tigul fork), plan ra-fetch-upstream / item ros-sync-fixes (replaces #26 / cram2#1163)

Plan
- Developer review on the fork; discuss the api-break with sdt code owners; then promote

Done
- move_branch moves the connection, one MoveBranchModification (1604c9a9fc)
- AddConnectionModification: live connection + original parent/offset, JSON as added
- OdometrySynchronizer writes relative to the drive frame
- sdt, cramph, giskardpy and coraplex move_branch tests green at 1604c9a9fc; PR description final

Next
- Developer closes Tigul#26 and cram2#1163
