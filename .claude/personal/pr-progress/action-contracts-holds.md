## Plan
- Contracts for actions on `action-contracts-holds`; Holding evidence is paused until the final form is clear and MUST be reopened before the draft PR is opened.

## Done
- Edits about an open object are stated as statements (`an(AddEffect)(...)`); a plain fact on a symbolic body raises `FactAboutOpenObject`; `RemoveEffect(effect=...)` as before (committed `6b6714a58a`, not pushed).
- `OpenAction`/`CloseAction` have effects on `Opened(mechanism, opened_fraction=0.25)` (`171bdb77ed`).
- Navigation drives (`NavigateAction`, `PathPlanningNavigateAction`) have `BecomesTrue(RobotAt(base_pose, arrival_threshold))` (committed `019e7c2903`, `f93802d740`, not pushed) ; the path drive faces its last pose by the base's front; `ContractChecking` anchors effect facts at the start (`Fact.anchored`).
- `CarryAction` is a `NavigateAction` with `holding_arms`; a contract tells watched facts (`MaintainFact`) from enforced ones (`EnforceFact`, `EnforceableFact.build_enforcement`); `HeldUpright` is the first enforced fact, `HeldBodyBinding` shared by task and watcher (committed `a89823841b`, not pushed).
- An enforced fact seen false after it was reached fails as `FactBecameFalse` (`0b111d6fc8`); torso, park (`ac1078a78d`) and `SetGripperAction` (`d5cfb787c4`) have effects; composites derive theirs from their steps (`2ac882acb2`); none pushed.
- Facts are plain dataclasses, judged by `is_true(context=...)`.
- Decided: real robot squeezes by the end effector's squeeze; lost hold fails as `FactBecameFalse`; `GraspOutcome.OBJECT_HELD` derives from the `Holding` effect (neither implemented yet).

## Next
- `MoveFingersToWidthAction` and `FixateObjectAction` stay without a contract. The `robot` field is left for a later PR; where `Fact` and `Holding` live.
- Before the draft: reopen Holding (MuJoCo check, width error on handles, fingertip-midpoint test, FactBecameFalse and OBJECT_HELD), update the artifact, labels (`new-feature`, `api-break`).
