PR #1057 (cram2), ready for review.

Plan:
- Wait for Naren's re-review of the changes requested on 2026-11-27.

Done:
- Both of Naren's threads addressed, replied to and resolved (2026-11-30):
  a0f197477c (find_node_by_id instead of a second id table), 6592cefe8b
  (NodeStatesReceiver.take_over_node_states replaces five copies). Pushed to origin.

- ichumuh's review of 2026-11-30 (after approving): six bugs, all confirmed by
  reading. User: small stopgaps only, since the sync plan removes the causes.
  1d46171545 (pushed): ReportedStatechart follows one goal, new receiver per
  copy; a broken statechart reports no node; GiskardActionClient drops feedback
  of goals no longer awaited. Each has a test that failed without it. Description
  has a "Stopgaps for the review findings" section. The bugs about the hidden
  abort reason and the choice for a node that never joined are left to
  giskard-and-executor-as-peers (both older than this PR).
- Tests at 1d46171545: cramph 955/2 skipped; ROS action_client 6, state_updates 2,
  child_choices 6, child_choice_exchange 21, giskard_client_executor 12,
  abort_exceptions 7, motion_server 63.
- Local env: main now needs krrood-random-events' C++ module; built in place
  (setup.py build_ext --inplace), git-ignored.

Next:
- 2026-11-30: replied to all six of ichumuh's threads (user approved). Resolved the
  four fixed ones; left open the abort-reason thread (answered his try-except question
  with a proposal for the peers step) and the choice thread, offering separate bug-fix
  PRs on main if needed before then. Waiting for ichumuh.
