<!-- BEGIN-PR-PROGRESS -->
## PR progress: fix/serve-query-until-client-done (cram2#1120, draft)

### Plan
- Make robokudo test_query independent of client timing: give the pipeline as long as the client waits and keep serving the query action server until the client exits.

### Done
- Reproduced both CI failures on main by delaying the spawned client (late get_result -> client timeout; late goal -> RUNNING after 20 ticks).
- Changed test_query.py only; reproductions, plain and CPU-starved runs pass; krrood check clean.
- Opened draft PR cram2#1120 with label bug-fix.

### Next
- Watch whether the robokudo job stays green on the PR.
<!-- END-PR-PROGRESS -->
