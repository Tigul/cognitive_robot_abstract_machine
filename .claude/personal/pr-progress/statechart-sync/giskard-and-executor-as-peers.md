## statechart-sync/giskard-and-executor-as-peers: Giskard and the plan executor synchronize as peers
Draft PR https://github.com/Tigul/cognitive_robot_abstract_machine/pull/29 (fork), base statechart-sync/statechart-synchronizer (cram2#1141). Suggested labels api-break, new-feature, bug-fix.
Decisions: inspector split off into inspector-follows-topic (user, 2026-12-08). Plan saves go through a scratch clone with origin cram2 (push disabled), notes remote the fork (user chose this). Client ownership is GiskardClientExecutor.framework (CORAPLEX), claimed on nodes; the client's context names no framework. An unticked copy publishes whole blocks (Giskard runs the nodes it adds); ticked copies publish structure copies.
Plan:
5. An aborted goal's error wins over a feedback error, which becomes its cause (#1057). Tests written (scratchpad/step5); ServerAskingForAChild ends canceled when asked.
6. Remove the "locally ticked" warnings (failure_handling.py, plan_transformation.py); test insertion on Giskard reaches the client.
7. Docs; PR description with api-break and migration.
Done: steps 1-3 (0b385503de). Step 4 (c832dc435d): client chooses on its copy, Giskard applies before its next tick; old side topic removed; echo of applied blocks fixed. cramph 1046/2, giskardpy statechart+executor+orm+sync 692/3, coraplex plan 75, test_ros2_stuff 377/1.
Next: step 5.
