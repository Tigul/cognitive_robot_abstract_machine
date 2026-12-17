## test/limit-pick-up-candidates: Try five candidates in the pick-up parameterization test
Draft PR cram2#1247 (from fork branch, origin=Tigul). No API break; no labels set.
Plan: pass candidates_to_try=5 in test_parameterization_of_pick_up; the test tolerates that no candidate succeeds (user's decision), so 50 candidates only cost runtime.
Done: call 69 s -> 15 s locally, test passes, format and check clean, pushed, draft PR opened.
Next: compare coraplex CI time once it runs; then compile and collision matrix update.
