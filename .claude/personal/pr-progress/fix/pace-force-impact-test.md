<!-- BEGIN-PR-PROGRESS -->
## PR progress: fix/pace-force-impact-test (cram2#1119, draft)

### Plan
- Make test_force_impact_node independent of CI load by pacing its executor in real time.

### Done
- Classified CI failures 11-25..12-01: test_force_impact_node is the recurring flake (10x, main + 5 PRs); apt outages and PR-specific breaks are not flakes.
- Paced the test with RealTimePacer and the default tick limit; 14/14 local runs pass (incl. CPU-starved and with its CI predecessor module); krrood check clean.
- Opened draft PR cram2#1119 with label bug-fix.

### Next
- Watch whether the giskardpy job stays green on the PR.
- Separately: robokudo test_query flake (20 ticks at 5 Hz too short for client discovery) - own PR, per user.
<!-- END-PR-PROGRESS -->
