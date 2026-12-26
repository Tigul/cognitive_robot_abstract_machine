## Plan
- Contracts for actions on `action-contracts-holds`, then a draft PR.

## Done (nothing pushed; decisions are in the Trilium note "Decisions")
- Facts are plain dataclasses judged by `is_true(context=...)`; edits about an open object are stated as statements.
- Effects of pick, place, open/close, drives, face, torso, park, `SetGripperAction`; `CarryAction` enforces `HeldUpright`; composites derive theirs from their steps.
- An enforced fact seen false after it was reached fails as `FactBecameFalse`.
- `main` (2907c671cf) merged as `30ad0ba3cc`.
- Holding finished: measured grasp width (`ad16559913`), `Holding` replaces `GraspOutcome` (`4b1b51575b`), body between the fingertips and `ObjectNotHeld` as a `FactBecameFalse` (`b93c5312fd`). Coraplex, physics, sdt, krrood causal and two-process carry tests pass.
- krrood's `CausalRelation` names outcomes only by type. Docs started: `doc/source/action_contracts.md`, `examples/action_effects.md`.

## Next
- Real robot: are contracts of actions Giskard ticks (pick, place) checked? Test a fact lost across two running processes; action-server grippers.
- Before the draft: update the artifact and the Trilium technical design, describe the API breaks and migration (`GraspOutcome` removed, `width_along_closing_axis` measures the material, `ObjectNotHeld` needs a `fact`; no labels, a workflow sets them).
- Open: grasps turned 25 degrees or more fail, because main's `StillGrasping` watch keeps the width planned before the box turned square to the pads. Where `Fact` and `Holding` live. Later PR: the `robot` field.
