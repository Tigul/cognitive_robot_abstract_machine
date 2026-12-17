## cache-planar-free-space: Cache the free space above a supporting surface in the world
Draft PR cram2#1254 (from fork branch, origin=Tigul). No API break; no labels set.
Plan: memoize the free-space graph on the world (cleared on model change), arguments in PlanarFreeSpaceSpecification; user chose memoize on the world over memoize on the annotation.
Done: failing test first, change, generate_orm ignores the new class, test_gcs 40 passed, memory leak/statechart/designator/semantic annotation tests 543 passed, format and check clean, pushed 7b2ef8250f; multi-robot file 454 s vs 476-493 s before.
Next: a state-only change (drawer opened) does not clear the cache, noted in the PR; then the tick skip rule in cramph compile (97 of 101 world-only recompiles change no node).
