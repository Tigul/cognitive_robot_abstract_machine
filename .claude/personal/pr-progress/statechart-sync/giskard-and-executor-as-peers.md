## statechart-sync/giskard-and-executor-as-peers: Giskard and the plan executor synchronize as peers
Draft PR https://github.com/Tigul/cognitive_robot_abstract_machine/pull/29 (fork), base statechart-sync/statechart-synchronizer (cram2#1141). Suggested labels api-break, new-feature, bug-fix.
Decisions: inspector split off into inspector-follows-topic (user, 2026-12-08). Plan saves go through a scratch clone with origin cram2 (push disabled), notes remote the fork. Aborted goal: abort error raised from feedback_error.
Decisions from the user's review (2026-12-09):
- Publishers always send whole blocks; each receiver builds the nodes it ticks and stand-ins for the rest (ReadingFramework). No publisher-side structure copies, no publish_change_blocks.
- Every node gets a ticking framework: a generic node takes its parent's, a top-level one the framework of the executor that ticks the statechart; explicit, fail when missing.
- Coraplex ticks the node choosing its child -> moves to partitioned-ticking. Until then the client's claim stays, made explicit, raising on a node another framework owns.
- ticks_its_copy (role split) decided after the refactor.
Plan:
1. Merge d116aa37f9 (#1141 review fixes) - StatechartLag moved into ChildChoiceClient.
2. Receiver decides node form (TDD).
3. Tick owner inherited from parent / executor; explicit claim.
4. Tests, push, reply on the 3 review comments, description.
Next: discuss ticks_its_copy after step 2; update partitioned-ticking notes.
