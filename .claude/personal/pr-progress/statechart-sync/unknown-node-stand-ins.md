## statechart-sync/unknown-node-stand-ins: read nodes another framework ticks as stand-ins
PR (ready for review): https://github.com/cram2/cognitive_robot_abstract_machine/pull/1037 (labels new-feature, api-break), stacked on #1030 (and #1004). Item unknown-node-stand-ins of plan statechart-synchronization.
Decided (user, 2026-11-20): robokudo/segmind nodes must not be imported by Giskard even where possible; a node names its ticking framework in the document; the reader builds only its own; no inheritance from the parent yet. Decided (user, 2026-11-30): the framework enum lives in cramph (cramph.data_types.Framework: CORAPLEX, GISKARDPY, ROBOKUDO, SEGMIND), so ticking_framework is a normal serialized field.
Plan: answer the review threads of Tigul, tomsch420, ichumuh on ticking_framework serialization.
Done: 7dd3371b0d serializes ticking_framework (Framework | None) as a field, ReadingFramework(reader=Framework); ORM now persists it. PR description updated. Tests at 7dd3371b0d: cramph 936/2 skipped, giskardpy test_motion_statechart 609, test_orm 2, coraplex test_plan 262/1 skipped; krrood check clean.
Open (in PR description): who sets ticking_framework (node-ownership); passing ReadingFramework (giskard-and-executor-as-peers); a stand-in written again carries only itself.
Next: reply to review threads when asked; review once #1004/#1030 progress.
