## statechart-sync/statechart-synchronizer: Giskard publishes the motion statechart on a topic, the client follows
PR https://github.com/cram2/cognitive_robot_abstract_machine/pull/1141 (ready, under upstream review; was Tigul#22). #1121 merged into cram2/main. Main checkout. Plan item statechart-synchronizer. Labels api-break, new-feature.
Decisions (user): child choices keep the ChildChoiceMessage side topic; the inspector keeps reading the feedback until the peers step; releasing held-back updates without a new update comes with the inspector (peers step); DataclassException stays the divergence catch (Tigul#22 thread open).
Plan (2026-12-09, review round of Abdelrhman + ichumuh, 7 threads):
1. Drop `raise NotImplementedError` from the abstract methods of topic_connection/topic_synchronizer.
2. Reply only: Callable[..., None] stays (keyword-only callables need a Protocol, which AGENTS.md forbids).
3. Client raises GiskardStatechartUpdateNotReceivedError when the feedback reports a position the copy does not catch up with for statechart_update_timeout (ichumuh, giskard_client_executor).
4. start_synchronizing forgets the divergences (ichumuh, statechart_stream).
5. A message counts as published only once its send returned (ichumuh, statechart_topic + TopicSynchronizer).
6. receive checks the statechart and holds under the application lock (ichumuh, statechart_stream).
7. Reply only: on Giskard every change of the choosing block comes from the client; block closes before the compile (ichumuh, child_choices).
Test-first; reply on every thread, reviewers resolve.
Done:
- 2026-12-09: stack pass restacked onto cram2/main (head 2f4220bd40, merge probe CLEAN).
Next:
- Implement 1-7, run sync/cramph/giskardpy ros2 tests, krrood check, push, reply, update description.
- User discusses the api-breaks with the code owners or Cramgineers.
- Later (peers step): client-published blocks, applying between ticks, inspector on the topic, abort-reason bug.
