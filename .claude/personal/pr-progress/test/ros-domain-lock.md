<!-- BEGIN-PR-PROGRESS -->
## PR progress: cram2#1183 (test/ros-domain-lock)

Plan
- Each test process claims a free ROS domain id (80-100) through a flock'd lock file in /tmp/cram_ros_domain_locks.

Done
- RosDomainRange/RosDomainClaim in test/ros_domain.py, conftest claims in pytest_configure and releases in pytest_unconfigure, NoFreeRosDomainError, tests; draft PR opened with label bug-fix.

Next
- Review. Possibly let the xdist controller skip its claim if 21 ids turn out too few.
<!-- END-PR-PROGRESS -->
