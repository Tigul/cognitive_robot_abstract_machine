PR #1103 (cram2), draft. Labels: api-break, new-feature.

Plan:
- Discuss the api-break (door.root is now the fixed frame; spawned door bodies
  renamed to <door>_panel) with the semantic digital twin code owners.

Done:
- Renamed the door's moving part from leaf to panel (7f67c8714a); merged
  cram2/main (035d8c34c8); 501 door-related tests pass; pushed to origin (2026-11-30).

Next:
- Mark ready for review only when the user says so.
