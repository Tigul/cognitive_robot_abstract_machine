## statechart-sync/statechart-synchronizer: Giskard publishes the motion statechart on a topic, the client follows
PR https://github.com/cram2/cognitive_robot_abstract_machine/pull/1141 (ready, under upstream review; was Tigul#22). #1121 merged into cram2/main. Main checkout. Plan item statechart-synchronizer. Labels api-break, new-feature.
Decisions (user): child choices keep the ChildChoiceMessage side topic; the inspector keeps reading the feedback until the peers step; releasing held-back updates without a new update comes with the inspector (peers step); DataclassException stays the divergence catch (Tigul#22 thread open).
Plan:
1. Naren's 2026-12-10 review (changes requested; ichumuh approved): commit+push the three fixes, reply on the 3 threads, update description.
2. Wait for the reviewers.
Done:
- 2026-12-10 (uncommitted, main merged in): test servers share base ServerPublishingOnTheStatechartTopic; try/except moved to StreamReceiver.apply_or_record_divergence; result path raises DivergedFromPublisherError itself, NotReceivedError lost its divergence field. sync+cramph 1101/2, giskardpy ros2 404/1, krrood check clean. Test with ROS_DOMAIN_ID=77 (other checkout runs Giskard on the shared domain).
- Open with reviewers: Callable[..., None] (offered lambdas); child-choice block marked received as a whole.
Next:
- Answer the reviewers' replies on the two open questions.
- User discusses the api-breaks with the code owners or Cramgineers.
- Later (peers step): client-published blocks, applying between ticks, inspector on the topic, abort-reason bug.
