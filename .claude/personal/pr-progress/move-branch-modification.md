PR cram2#1174 (promoted from Tigul#30, closed), plan ra-fetch-upstream / item ros-sync-fixes

Plan
- Upstream review on cram2#1174; discuss the api-break with the sdt code owners

Done
- move_branch moves the connection, one MoveBranchModification; merged main (f5a0723304)
- Luca's review answered (6883e8cf8a): 6DoF moves by offset so rollback is exact; get_parent_connection_by_child_id un-memoized; connection_as_added restores original offset; 3 threads replied + resolved; description updated

Next
- Wait for Luca/Naren re-review; follow-up for moving TF-tracked Connection6DoF (TfFrameSynchronizer)
