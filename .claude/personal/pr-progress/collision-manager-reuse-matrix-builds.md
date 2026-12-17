## collision-manager-reuse-matrix-builds: Build the collision matrix only when temporary rules change it
Draft PR cram2#1258 (from fork branch, origin=Tigul). No API break; no labels set.
Plan: skip the rebuild when no rule is taken out, and reuse the order check's matrix for the update; pr2 subset: 588 builds 18.9 s -> 405 builds 16.7 s.
Done: two failing tests first, change, collision tests and giskardpy collision tests same 11 failures as main, format and check clean, pushed 9a7292fc60.
Next: remaining builds follow model changes: AllowCollisionForAdjacentPairs/AllowNonRobotCollisions _update expand every pair (about 3.8 s of 11 s); group-based allow rules need an API discussion with the code owners (allowed_collision_pairs); whole-file time not measured.
