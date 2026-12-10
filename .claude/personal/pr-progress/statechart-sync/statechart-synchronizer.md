## statechart-sync/statechart-synchronizer: Giskard publishes the motion statechart on a topic, the client follows
PR https://github.com/cram2/cognitive_robot_abstract_machine/pull/1141 (ready, under upstream review; was Tigul#22). #1121 merged into cram2/main. Main checkout. Plan item statechart-synchronizer. Labels api-break, new-feature.
Decisions (user): child choices keep the ChildChoiceMessage side topic; the inspector keeps reading the feedback until the peers step; releasing held-back updates without a new update comes with the inspector (peers step); DataclassException stays the divergence catch (Tigul#22 thread open).
Plan:
1. Wait for the reviewers (Naren: changes requested 2026-12-10, answered; ichumuh approved; Abdelrhman).
Done:
- d64900a430 (on cram2/main merge 9be87b959d): Naren's 3 threads fixed+replied (reviewers resolve), description updated. Shared test-server base; StreamReceiver.apply_or_record_divergence; result path raises DivergedFromPublisherError. sync+cramph 1101/2, giskardpy ros2 404/1, sdt test_ros 359/1, krrood check clean. Test with ROS_DOMAIN_ID=77 (other checkout runs Giskard on the shared domain).
- Open with reviewers: Callable[..., None] (offered lambdas); child-choice block marked received as a whole.
Next:
- Answer the reviewers' replies on the two open questions.
- User discusses the api-breaks with the code owners or Cramgineers.
- Later (peers step): client-published blocks, applying between ticks, inspector on the topic, abort-reason bug.
