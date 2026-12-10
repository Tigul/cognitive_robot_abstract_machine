## statechart-sync/giskard-and-executor-as-peers: Statechart peers: partitioned ticking, cancellation, shared clock, inspector on the topic
Draft PR https://github.com/Tigul/cognitive_robot_abstract_machine/pull/29 (fork), base statechart-sync/statechart-synchronizer (cram2#1141, lands alone). Labels to suggest: api-break, new-feature, bug-fix.
Decisions (user, 2026-12-10): rest of the plan lands here; generic-modification-log deferred; cross-peer conditions read life cycle and observation. Plan saves via the scratch clone. Approved plan: ~/.claude/plans/elegant-shimmying-feather-of-62562430-8885-428b-a824-fda791501510.md
Plan:
4. follower only receives (publish_change_blocks goes)
5. peer presence by statechart id in cramph.ros; peer left cancels; CancelStatechart reaches all peers
6. history items carry time; merged history; plotters on time axis
7. statechart fetch service + inspector on the topic; feedback payloads and ReportedStatechart go
8. docs, description, records
Done: steps 0-1 (1b50b2f1aa); steps 2-3 (00c96ea1ff, local, unpushed). Uncommitted: written_variables travel with node states (stand-ins register them); MoveBranch inherits no framework, reattach names Giskard (user's call); RealRobotPlanExecutor gets RosNodeAccess; structuring_framework/structure_owner removed and statechart_synchronization_plan.md deleted (user, 2026-12-10).
Next: real stretch demo green, ORM regen, suites, commit, push; steps 4-8. Ask: 0.05 s tick default.
