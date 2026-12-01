## Plan
- LaserScanToSemDTConverter maps NaN and out-of-range beams to inf (Tigul#24), split from lidar-readings (#23).

## Done
- Tests first (fail on main), fix, test_laser_scan_converter passes at the PR head.

## Next
- Fork review, then promote to cram2 with the bug-fix label.
