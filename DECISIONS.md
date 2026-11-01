# Decisions

Log every design decision here **before** looking at results that depend on it: thresholds, starting values, tool choices, scope cuts. The report cites this file.

| Date | Task | Decision | Reason | Who |
| --- | --- | --- | --- | --- | --- |
| 2026-10-09 | Proposal | Two scenarios only: same direction (S1) and opposite direction (S2) | Professor's advice to limit scope | team |
| 2026-10-09 | Proposal | Decision options LEFT, RIGHT, STRAIGHT | Professor's suggested minimal planner | team |
| 2026-10-09 | Proposal | No human-subject survey; ETH/UCY as the human reference | Ethics approval unlikely within the course | team |
| 2026-10-19 | Plan | Live Gazebo + HuNavSim demo is a required deliverable | Team decision | team |
| 2026-10-25 | T1.3 | Each member works in their own course VM copy (eecsvm 4421), set to 12 GB RAM and 6 CPUs | Course image already has Ubuntu 22.04 and ROS 2 Humble; the 4 GB default is too small for Gazebo, Nav2 and an SLM together | Kumar |
| 2026-10-25 | T1.3 | Gazebo Sim 6 (Fortress) comes from ros-humble-ros-gz; no OSRF repository | ros-gz already installs a working Fortress (6.18.0); one package source avoids version clashes | Kumar |
| 2026-10-27 | Process | Squash and merge only; PR title (task ID first) is the commit message; delete merged branches with git branch -D | One commit per task on main; review-fix commits stay in the PR | team |
| 2026-10-29 | T1.5 | Corridor 20 m x 3.0 m; S1 agents at x 5.0 and 8.0 (+x, 0.25 m/s, waypoints 4.5 and 16.5); S2 agents at x 16.5 and 14.0 (-x, 0.5 m/s, waypoints 3.5 and 16.5); goal_radius 1.2 m; S2 heading h=0.0; overhead camera disabled in base world | S1 speed 0.25 m/s accounts for RTF ~0.47 so sim speed (~0.53 m/s) stays below robot 0.8 m/s max for overtaking; cyclic patrol prevents wall drift; h=0.0 avoids TrajectoryPose frame inversion; camera disabled to keep RTF > 0.6 | Tirth |
| 2026-10-29 | T1.7 | Pausing Gazebo Fortress causes HuNavSim agents to teleport on resume due to wall-clock integration; Phase 1 adopts proposal fallback (continuous execution / async evaluation without GUI pause) | HuNavSim v2.0 integrates using system clock rather than /clock | Tirth |
| | T1.9 | A0 decision interval and perception radius (starting values): | | |
| | T1.9 | Waypoint look-ahead and sideways offset (starting values): | | |
| | T2.1 | Seed ranges: tuning 1 to 10, final 101 to 120 | Never overlap | |
| | T2.1 | HuNavSim behaviours used (threatening excluded?): | | |
| | T2.2 | B2 choice (Social Force or ORCA): | | |
| | T2.4 | Trajectory-intersection horizon and distance threshold: | | |
| | T2.5 | ETH/UCY encounter filters and window length: | | |
