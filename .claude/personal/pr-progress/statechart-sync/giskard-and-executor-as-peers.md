## statechart-sync/giskard-and-executor-as-peers: Giskard and the plan executor synchronize as peers
Draft PR https://github.com/Tigul/cognitive_robot_abstract_machine/pull/29 (fork), base statechart-sync/statechart-synchronizer (cram2#1141). Suggested labels api-break, new-feature, bug-fix.
Decisions: inspector split off into inspector-follows-topic (user, 2026-12-08). Plan saves go through a scratch clone with origin cram2 (push disabled), notes remote the fork. Aborted goal: abort error raised from feedback_error.
User review 2026-12-09: blocks travel whole, receivers pick node form (ReadingFramework); every node gets a ticking framework (class, else parent, top-level from executor; terminal nodes none); coraplex ticking the choosing node moved to partitioned-ticking (plan saved), claim stays explicit (claim_choosing_nodes raises).
Done (pushed f9aac0ac36): f9aac0ac36 role split (StatechartSynchronizer follower / TickedStatechartSynchronizer executor extension, ticks_its_copy gone); merge of d116aa37f9 (StatechartLag into ChildChoiceClient); 99cebbfd17 whole blocks; 77c82e75c8 tick owners + explicit claim; docs; description; replies on the 3 comments. Tests at f9aac0ac36: cramph 1057/2, giskardpy non-ROS 1077/3 (+2 pre-existing collision_matrix_tool failures), test_ros2_stuff 382/1, coraplex+sync 351/3, krrood check clean.
Next:
- Open: nothing fails for a node without ticking framework (only possible when no executor names one).
- User review; api-break discussion with code owners; promote once #1141 lands.
