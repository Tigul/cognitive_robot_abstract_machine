## fix/pin-drake-below-1.59 — cram2 PR #1197 (draft, label bug-fix)
Plan: pin `drake<1.59` in semantic_digital_twin's `iris` extra; drake 1.59 logs with
lineno=None, which breaks pytest log capture in test_gcs_polygons.py (path_from_to).
Done (2026-12-14): reproduced locally (1.59: 2 failed; 1.58: 12 passed), committed, pushed, PR opened.
Next: watch CI of #1197; lift the pin once drake fixes lineno (no upstream drake issue found/filed yet).
Separate: probabilistic models CI failure on main not yet looked at.
