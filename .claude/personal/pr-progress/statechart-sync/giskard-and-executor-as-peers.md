## statechart-sync/giskard-and-executor-as-peers: Statechart peers: partitioned ticking, cancellation, shared clock, inspector on the topic
Draft PR https://github.com/Tigul/cognitive_robot_abstract_machine/pull/29 (fork), base statechart-sync/statechart-synchronizer (cram2#1141, lands alone). Labels to suggest: api-break, new-feature, bug-fix.
Decisions (user, 2026-12-10): the rest of the plan lands in this PR (partitioned ticking, inspector on the topic, cancellation + peer liveness, common history clock); generic-modification-log stays deferred; cross-peer conditions read life cycle and observation, one message late. A peer that stops announcing itself cancels the statechart on the others. Plan saves go through the scratch clone (origin cram2 push disabled, notes remote fork). Approved plan: ~/.claude/plans/elegant-shimmying-feather-of-62562430-8885-428b-a824-fda791501510.md
Plan:
0. merge synchronizer branch (c8c49bf54c) + cram2/main, baseline tests
1. partitioned tick in cramph (CompiledTick holds other peers' nodes; publish/apply only own/foreign states; terminal nodes computed by every peer)
2. Giskard reads goals with ReadingFramework(GISKARDPY)
3. RealRobotPlanExecutor ticks CORAPLEX nodes; GiskardClientExecutor only hands over + result; ChildChoiceClient, StatechartLag, claim_choosing_nodes go
4. follower only receives (publish_change_blocks goes)
5. peer presence keyed by statechart id in cramph.ros; peer left cancels; CancelStatechart reaches all peers
6. history items carry time; merged history; plotters on time axis
7. statechart fetch service + inspector on the topic; feedback payloads and ReportedStatechart go
8. docs, description, records
Done: role split f9aac0ac36 and earlier steps (see description); plan.yaml folded (e40173c984 on claude/personal-notes).
Next: step 0.
