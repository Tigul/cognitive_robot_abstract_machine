## statechart-sync/giskard-and-executor-as-peers: Giskard and the plan executor synchronize as peers
Draft PR https://github.com/Tigul/cognitive_robot_abstract_machine/pull/29 (fork), base statechart-sync/statechart-synchronizer (cram2#1141). Suggested labels api-break, new-feature, bug-fix.
Decisions: inspector split off into inspector-follows-topic (user, 2026-12-08). Plan saves go through a scratch clone with origin cram2 (push disabled), notes remote the fork (user chose this). Client ownership is GiskardClientExecutor.framework (CORAPLEX), claimed on nodes; the client's context names no framework. An unticked copy publishes whole blocks (Giskard runs the nodes it adds); ticked copies publish structure copies. Aborted goal: abort error raised from feedback_error.
Plan: all 7 steps done.
Done: steps 1-3 (0b385503de), 4 (c832dc435d), 5 (5db68689ef), 6 (a5f825edc0), 7 docs (0be62d3105); PR description has the api-break and migration section. cramph 1046/2, giskardpy statechart+executor+orm+sync 692/3, coraplex plan 75, test_ros2_stuff 377/1.
Next: user review; discuss the api-break with the cramph/giskardpy code owners or Cramgineers; promote once #1141 lands.
