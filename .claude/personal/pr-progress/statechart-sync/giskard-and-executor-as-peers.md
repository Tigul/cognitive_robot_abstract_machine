## statechart-sync/giskard-and-executor-as-peers: Giskard and the plan executor synchronize as peers
Draft PR https://github.com/Tigul/cognitive_robot_abstract_machine/pull/29 (fork), base statechart-sync/statechart-synchronizer (cram2#1141). Suggested labels api-break, new-feature, bug-fix.
Decisions: inspector split off into inspector-follows-topic (user, 2026-12-08). Plan saves go through a scratch clone with origin cram2 (push disabled), notes remote the fork: basstler 4.4.0 refuses saves from the fork (user chose this). An unticked copy publishes via publish_change_blocks(), so #1141's divergence fixture stays unchanged.
Plan:
4. giskardpy: Giskard's context names GISKARDPY, the client's CORAPLEX; the client claims unowned choosing nodes, chooses on its copy in the feedback callback, publishes blocks; remove the side topic, ChildChoiceMessage, ChildSentByClient, ChildChoiceClient, ChildRequest, WAITING_FOR_CHILD. Rewrite their tests (~1600 lines) against the new exchange, keeping the scenarios.
5. An aborted goal's error wins over a feedback error (#1057).
6. Remove the "locally ticked" warnings (failure_handling.py, plan_transformation.py); test insertion on Giskard reaches the client.
7. Docs; PR description with api-break and migration.
Done: steps 1-3 (structure owner chooses/gives up; giving up recorded; ticked copy applies before its next tick) pushed as 0b385503de. cramph 1039/2, sync 57, giskardpy statechart+executor 633/3, test_ros2_stuff 381/1.
Next: step 4.
