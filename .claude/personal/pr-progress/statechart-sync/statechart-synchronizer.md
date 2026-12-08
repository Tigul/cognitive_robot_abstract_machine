## statechart-sync/statechart-synchronizer: Giskard publishes the motion statechart on a topic, the client follows
PR https://github.com/cram2/cognitive_robot_abstract_machine/pull/1141 (ready; was Tigul#22), stacked on cram2#1121 (statechart-sync/statechart-stream), main checkout. Plan item statechart-synchronizer. Suggested labels api-break, new-feature.
Decisions (user): child choices keep the ChildChoiceMessage side topic; the inspector keeps reading the feedback until the peers step; releasing held-back updates without a new update comes with the inspector (peers step); DataclassException stays the divergence catch (Tigul#22 thread open).
Plan:
1. Keep #1121 and #1141 in step with review fixes and cram2 main.
Done:
- 2026-12-08: Simon's (ichumuh) blocking finding on #1121 fixed in c315c855c9 (an update requires only positions of its own statechart's streams; test_a_copy_that_published_follows_the_next_statechart). cram2/main merged into #1121 as 86b82f0864 (+052264908a from_world(world=)); merged into #1141 as 5957553e41 (#1161's echo drop kept via abstract TopicConnection._is_own_message). Pushed both, replied to Simon (thread left for him), both descriptions updated.
- Tests on 5957553e41: krrood_synchronization 57; cramph 1033/2; sdt test_ros 359/1; giskardpy test_ros2_stuff 381/1; giskardpy statechart+executor 623/3. On #1121: sync 53, cramph 1019/2. krrood check --since cram2/main clean on both.
Next:
- User discusses the api-breaks (giskardpy constructors, client behaviour, TopicSynchronizer, message format) with the code owners or Cramgineers.
- Later (peers step): client-published blocks, applying between ticks, inspector on the topic (then drop the feedback payload and #1057 stopgaps), abort-reason bug.
