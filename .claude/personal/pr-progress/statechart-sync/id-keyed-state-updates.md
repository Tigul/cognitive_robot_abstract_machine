PR #1057 (cram2), draft.

Plan:
- Address Naren's two review threads (2026-11-27): reuse Statechart.find_node_by_id in
  ReportedNodeStates._indices_in; combine the repeated parse-and-take-over of NODE_STATES.

Done:
- Both fixes in the working tree (uncommitted, 2026-11-30): _indices_in uses
  find_node_by_id; NodeStatesReceiver.take_over_node_states(payload, statechart) replaces
  five copies; GiskardClientExecutor._follow_states inlined. New test
  test_the_node_states_of_a_payload_are_taken_over. cramph + giskardpy ROS tests pass.

Next:
- On the user's go: commit, push to origin (Tigul fork), reply to and resolve both threads.
- Branch is 340 commits behind main; merge main before further work.
