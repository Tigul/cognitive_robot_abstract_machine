## statechart-sync/giskard-and-executor-as-peers: Statechart peers: partitioned ticking, cancellation, shared clock, inspector on the topic
Draft PR https://github.com/Tigul/cognitive_robot_abstract_machine/pull/29 (fork), base statechart-sync/statechart-synchronizer (cram2#1141, lands alone). Labels to suggest: api-break, new-feature, bug-fix.
Decisions (user, 2026-12-10): rest of the plan lands here; generic-modification-log deferred; cross-peer conditions read life cycle and observation; written variables travel; MoveBranch framework named where added; structuring_framework removed; old plan md deleted; follower client keeps opt-in announcing (Simon), peers always announce; history clock = wall clock, injectable via StatechartContext.clock; tick default 0.05 s kept. Plan saves via the scratch clone. Approved plan: ~/.claude/plans/elegant-shimmying-feather-of-62562430-8885-428b-a824-fda791501510.md
Plan:
8. merge cram2/main, docs (giskardpy client/server), description, plan.yaml, Trilium
Done: steps 0-7 pushed (1b50b2f1aa, 00c96ea1ff, ec30a9e88f, cbf8961cdc, 90820e085a, 0d596960ec, 4a6a21ec5d, b47f38ffaa; all suites green at b47f38ffaa); description current. Process-boundary tests need their own ROS_DOMAIN_ID (other sessions share the graph).
Next: step 8 (branch is behind cram2/main). Open for user: 0.5 s node_states_repeat_period.
