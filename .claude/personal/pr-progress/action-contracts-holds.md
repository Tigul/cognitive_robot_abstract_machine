## Plan
- Merge cram2/main into `action-contracts-holds`, then judge `Holding` by one piece of evidence per executor.
- Evidence for physical and real runs: fingertip separation against the body's width along the closing axis, with main's `StillGrasping` thresholds.
- Next: contracts for the other actions, edits about an open object, the `robot` field, where `Fact` and `Holding` live.

## Done
- Merged cram2/main (d3fe5c84c4), tests green, nothing pushed.
- `SeparationThresholds` in giskardpy owns main's missed/let-go arithmetic; `StillGrasping` uses it.
- `FingertipsAtBodyWidth` reasoning (w from the body, e from the end effector's squeeze) in the physical and real executors via `FingertipJudgingPlanExecutor`; kinematic keeps `ContactOnEveryFinger`.
- `build_observation` takes the context, so the reasoning of the executor provides the per-tick observation too.
- Real executor now closes with the robot's gripper squeeze (HSR reference); reason for the old 0 asked of main's author.

## Next
- Ask the author of the squeeze commit why the real robot kept squeeze 0.
- Decide whether `ObjectNotHeld` and `FactBecameFalse` relate, and whether `GraspOutcome.OBJECT_HELD` derives from the `Holding` effect.
- Update the artifact and Trilium notes; decide on a push to the fork.
