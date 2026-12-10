## statechart-sync/giskard-and-executor-as-peers: Statechart peers: partitioned ticking, cancellation, shared clock, inspector on the topic
Draft PR https://github.com/Tigul/cognitive_robot_abstract_machine/pull/29 (fork), base statechart-sync/statechart-synchronizer (cram2#1141, lands alone). Labels to suggest: api-break, new-feature, bug-fix.
Decisions (user, 2026-12-10): rest of the plan lands here; generic-modification-log deferred; cross-peer conditions read life cycle and observation; written variables travel; MoveBranch framework named where added; structuring_framework removed; old plan md deleted; follower client keeps opt-in announcing (Simon), peers always announce. Plan saves via the scratch clone. Approved plan: ~/.claude/plans/elegant-shimmying-feather-of-62562430-8885-428b-a824-fda791501510.md
Plan:
5. peer presence by statechart id in cramph.ros; peer left cancels; CancelStatechart reaches all peers
6. history items carry time; merged history; plotters on time axis
7. statechart fetch service + inspector on the topic; feedback payloads and ReportedStatechart go
8. merge cram2/main, docs, description, records
Done: steps 0-4 pushed (1b50b2f1aa, 00c96ea1ff, ec30a9e88f, cbf8961cdc, 90820e085a); description rewritten. Process-boundary tests need their own ROS_DOMAIN_ID (other sessions share the graph).
Next: step 5 (presence in cramph.ros by statechart id; peer executor cancels the goal in finally; raises when a peer left). Ask: 0.5 s node-state repeat. 0.05 s coraplex tick kept (user). History clock: wall clock, injectable via context (user).
