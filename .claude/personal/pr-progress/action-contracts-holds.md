## Plan
- Contracts for actions on `action-contracts-holds`. Holding evidence is paused and MUST be reopened before the draft PR is opened.

## Done (nothing pushed; decisions are in the Trilium note "Decisions")
- Facts are plain dataclasses judged by `is_true(context=...)`; edits about an open object are stated as statements.
- Effects: pick, place, open/close, drives (`RobotAt`), face (`RobotFacing`), torso, park, `SetGripperAction`; `CarryAction` enforces `HeldUpright`; composites derive theirs from their steps (`2ac882acb2`).
- An enforced fact seen false after it was reached fails as `FactBecameFalse`.
- `main` (2907c671cf) merged as `30ad0ba3cc`: `RobotAt` has a position and an orientation threshold; coraplex ticks the contract watchers. 1228 coraplex tests and the two-process carry test pass.
- Decided, not implemented: a lost hold fails as `FactBecameFalse`; `GraspOutcome.OBJECT_HELD` derives from the `Holding` effect.

## Next
- Reopen Holding: MuJoCo check, width error on handles, fingertip-midpoint test, `FactBecameFalse` against main's `ObjectNotHeld`, OBJECT_HELD.
- Real robot: are contracts of actions Giskard ticks (pick, place) checked? Test a fact lost across two processes; action-server grippers.
- Before the draft: update the artifact, describe the API breaks and migration (no labels, a workflow sets them).
- Open: where `Fact` and `Holding` live. Later PR: the `robot` field.
