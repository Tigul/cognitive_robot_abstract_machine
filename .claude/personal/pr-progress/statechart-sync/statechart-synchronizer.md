## statechart-sync/statechart-synchronizer: Giskard publishes the motion statechart on a topic, the client follows
PR https://github.com/cram2/cognitive_robot_abstract_machine/pull/1141 (ready, under upstream review; was Tigul#22). #1121 merged into cram2/main. Main checkout. Plan item statechart-synchronizer. Labels api-break, new-feature.
Decisions (user): child choices keep the ChildChoiceMessage side topic; the inspector keeps reading the feedback until the peers step; releasing held-back updates without a new update comes with the inspector (peers step); DataclassException stays the divergence catch (Tigul#22 thread open).
Plan:
1. Fix CI on d116aa37f9: StatechartLag failed the stretch demo (copy trailing each feedback by one never reset); now times out per awaited position. sdt test_body_in_region also fails on main (not ours).
2. Wait for the reviewers (Abdelrhman: changes requested; ichumuh) on the 2026-12-09 round.
Done:
- 2026-12-09: review round fixed in d116aa37f9: numbering_as_next (number counted only after send), start_synchronizing forgets divergences, receive checks+holds under _application_lock, StatechartLag fails a goal lagging behind feedback, abstract methods without raise. Replied on all 7 threads (reviewers resolve). Description updated.
- Reply only, open questions to reviewers: Callable[..., None] (offered lambdas); child-choice block marked received as a whole (offered a guard: close Giskard's own changes first).
- Tests on d116aa37f9: sync+cramph 1096/2; sdt test_ros 359/1; giskardpy test_ros2_stuff 375/2. krrood check clean.
Next:
- Answer the reviewers' replies on the two open questions.
- User discusses the api-breaks with the code owners or Cramgineers.
- Later (peers step): client-published blocks, applying between ticks, inspector on the topic, abort-reason bug.
