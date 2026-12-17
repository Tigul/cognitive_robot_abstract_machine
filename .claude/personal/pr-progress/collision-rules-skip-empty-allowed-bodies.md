## collision-rules-skip-empty-allowed-bodies: Skip the walk over every collision check when no body is allowed
Draft PR cram2#1255 (from fork branch, origin=Tigul). No API break; no labels set.
Plan: AllowCollisionRule.apply_to_collision_matrix returns early when no body is allowed; measured on the pr2 tests of the multi-robot file: 446 updates 17.7 s -> 12.1 s.
Done: failing test first (identity of the checks set), fix, test_collision_checking 160 passed, giskardpy collision tests same 11 failures as main (ROS stamp, tick limit), format and check clean, pushed 00c67b4b9d.
Next: remaining cost per update: AllowCollisionForEndEffector and SelfCollisionMatrixRule apply (non-empty bodies), AllowCollisionForAdjacentPairs/AvoidExternalCollisions/AllowNonRobotCollisions _update, AvoidCollisionRule.apply; whole-file time not measured yet.
