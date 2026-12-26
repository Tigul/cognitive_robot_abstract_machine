## Plan
- Contracts for actions on `action-contracts-holds`; draft PR Tigul#31, under review by the user.

## Done (pushed to the fork at `f73f1802d5`; decisions are in the Trilium note "Decisions")
- Facts are plain dataclasses judged by `is_true(context=...)`; edits about an open object are stated as statements.
- Effects of pick, place, open/close, drives, face, torso, park, `SetGripperAction`; `CarryAction` enforces `HeldUpright`; composites derive theirs from their steps.
- An enforced fact seen false after it was reached fails as `FactBecameFalse`.
- `main` (2907c671cf) merged as `30ad0ba3cc`.
- Holding finished: measured grasp width (`ad16559913`), `Holding` replaces `GraspOutcome` (`4b1b51575b`), body between the fingertips and `ObjectNotHeld` as a `FactBecameFalse` (`b93c5312fd`). Coraplex, physics, sdt, krrood causal and two-process carry tests pass.
- `StillGrasping` measures the object between the fingertips while they close (25 degree grasps now hold); `ObjectNotHeldError` needs an `object_width`.
- krrood's `CausalRelation` names outcomes only by type. Docs started: `doc/source/action_contracts.md`, `examples/action_effects.md`.

## Next
- Real robot: are contracts of actions Giskard ticks (pick, place) checked? Test a fact lost across two running processes; action-server grippers.
- Handle the user's review. Before asking others: update the artifact and the Trilium technical design, discuss the API breaks (listed in the PR description) with the code owners.
- Open: grasps turned 27 degrees or more fail, because the closing goal keeps the planned width and barely presses on the box. On a real robot the model box does not turn with the real one, so the watch still judges by the planned width there. Two PR2 base collision tests (`comes_to_rest_in_front_of_a_wall`) fail on main's code too. Where `Fact` and `Holding` live. Later PR: the `robot` field.
