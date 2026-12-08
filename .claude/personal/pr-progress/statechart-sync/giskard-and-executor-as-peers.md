## statechart-sync/giskard-and-executor-as-peers: Giskard and the plan executor synchronize as peers
Draft PR https://github.com/Tigul/cognitive_robot_abstract_machine/pull/29 on the fork, base statechart-sync/statechart-synchronizer (cram2#1141), main checkout. Plan item giskard-and-executor-as-peers. Suggested labels api-break, new-feature, bug-fix (fork has none).
Decisions: inspector split off into inspector-follows-topic (user, 2026-12-08), so the feedback keeps STATECHART/CHANGE_BLOCKS/NODE_STATES/GOAL_ID. Plan saves go through a clone whose origin is cram2 (push disabled) and whose notes remote is the fork, because basstler 4.4.0 refuses to save from the fork checkout (user chose this).
Plan (tests first for each):
1. cramph: only the structure owner chooses or gives up during a tick (#1058 finding 8, both test cases).
2. cramph: giving up is recorded as a change, so a copy repeats it.
3. cramph: a ticked copy applies received updates before the next tick; an unticked copy publishes change blocks only; drop the synchronizer warning.
4. giskardpy: Giskard's context names GISKARDPY, the client's CORAPLEX; the client claims unowned choosing nodes, chooses on its copy in the feedback callback and publishes blocks; remove the child-choice side topic, ChildChoiceMessage/ChildSentByClient/ChildChoiceClient/ChildRequest, WAITING_FOR_CHILD.
5. giskardpy: an aborted goal's error wins over a feedback error (#1057).
6. Remove the "locally ticked" warnings in failure_handling.py and plan_transformation.py; test insertion on Giskard reaches the client.
7. Docs, PR description with api-break and migration.
Done: plan saved (inspector split, notes trimmed, roadmap condensed to 4.4.0's format), branch and draft PR opened.
Next: step 1.
