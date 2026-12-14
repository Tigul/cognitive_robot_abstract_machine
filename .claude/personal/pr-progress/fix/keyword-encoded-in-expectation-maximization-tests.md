## fix/keyword-encoded-in-expectation-maximization-tests — cram2 PR #1199 (draft, label bug-fix)
Plan: test-only fix; #1193's tests call encoded()/host_copy() positionally, #1182 made them keyword-only.
Done (2026-12-14): 3 encoded -> events=, 12 host_copy -> array=; file passes locally (83 passed, 3 skipped;
needed rustworkx 0.18.1 from a scratch dir, local env has 0.17.1 without bfs_layers). Committed, pushed, PR opened.
Next: watch CI of #1199.
