## fix/perception-stand-in-shutdown: End the perception pipeline stand-in on SIGINT
Draft PR cram2#1245 (from fork branch, origin=Tigul). No API break; no labels set.
Plan: leave SIGINT at its default action in test/dataset/perception_pipeline_stand_in.py, so StandaloneProcess.stop no longer waits out its 60 s timeout; test that the process ends by SIGINT.
Done: failing test first (exit code -9), fix, test_perception_process_boundary.py 4 passed in 21 s, krrood format and check clean; pushed 7e1f302a76, draft PR opened.
Next: mark ready for review when the user asks; compare coraplex CI time once it runs.
