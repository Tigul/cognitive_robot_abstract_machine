## statechart-sync/giskard-and-executor-as-peers: Statechart peers: partitioned ticking, cancellation, shared clock, inspector on the topic
Draft PR https://github.com/Tigul/cognitive_robot_abstract_machine/pull/29 (fork), base statechart-sync/statechart-synchronizer (cram2#1141, lands alone). Labels to suggest: api-break, new-feature, bug-fix.
Decisions (user, 2026-12-10): rest of the plan lands here; generic-modification-log deferred; cross-peer conditions read life cycle and observation. Plan saves via the scratch clone. Approved plan: ~/.claude/plans/elegant-shimmying-feather-of-62562430-8885-428b-a824-fda791501510.md
Plan:
4. follower only receives (publish_change_blocks goes)
5. peer presence by statechart id in cramph.ros; peer left cancels; CancelStatechart reaches all peers
6. history items carry time; merged history; plotters on time axis
7. statechart fetch service + inspector on the topic; feedback payloads and ReportedStatechart go
8. docs, description, records
Done: steps 0-1 (1b50b2f1aa); steps 2-3 (00c96ea1ff, local, unpushed): GiskardPeerExecutor, goal statechart_position, copies build only own nodes, ownership only once shared, giskardpy terminal nodes Giskard-only (deviation, report), RealRobotPlanExecutor tick_duration 0.05 s (provisional).
Blocked: real stretch demo process-boundary test - PlaceAction (HasVariablePoses) sets float variables Giskard's motions read; asked user how to carry them.
Next: that decision, push, steps 4-8; ask about structuring_framework (only tests set it).
