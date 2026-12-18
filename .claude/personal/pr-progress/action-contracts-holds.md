## Plan
- Contracts for actions on `action-contracts-holds`; Holding evidence is paused until the final form is clear and MUST be reopened before the draft PR is opened.

## Done
- Merged cram2/main; `Holding` judged by fingertips in physical and real runs (committed `0b7e62c37d`, not pushed).
- Edits name effects by role: `RemoveEffect(effect_type, fact_type)` works on open objects (committed `41afb3df27`, not pushed).
- Facts are plain dataclasses, not krrood predicates; judged by `is_true(context=...)` (committed `2bab196150`, not pushed).
- Decided: real robot squeezes by the end effector's squeeze; lost hold fails as `FactBecameFalse`; `GraspOutcome.OBJECT_HELD` derives from the `Holding` effect (neither implemented yet).

## Next
- `AddEffect` and `MaintainFact` still name a concrete body and fail on an open object: role form or a clear error.
- Contracts for the other ~26 actions; the `robot` field; where `Fact` and `Holding` live.
- Before the draft: reopen Holding (MuJoCo check, width error on handles, fingertip-midpoint test, FactBecameFalse and OBJECT_HELD), update the artifact, labels (`new-feature`, `api-break`).
