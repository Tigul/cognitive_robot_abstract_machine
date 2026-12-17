## test/limit-pick-up-candidates: Remove test_plan.py, whose tests other tests cover
Draft PR cram2#1247 (from fork branch, origin=Tigul). No API break; no labels set.
Plan: delete test_plan.py (three old tests with equivalents elsewhere); move the one missing assertion, torso position after a two-motion sequence, to test_plan_execution.py.
Done: equivalents checked, new test fails without the second motion, format and check clean, squashed to one commit 91f621d160, force-pushed to the fork branch, PR retitled.
Next: compare coraplex CI time once it runs; then compile and collision matrix update. Not covered any more: FullyFactorizedRegistry named explicitly, a sampled pick-up run end to end.
