# Decisions

Log every design decision here **before** looking at results that depend on it: thresholds, starting values, tool choices, scope cuts. The report cites this file.

| Date | Task | Decision | Reason | Who |
| --- | --- | --- | --- | --- |
| 2026-10-09 | Proposal | Two scenarios only: same direction (S1) and opposite direction (S2) | Professor's advice to limit scope | team |
| 2026-10-09 | Proposal | Decision options LEFT, RIGHT, STRAIGHT | Professor's suggested minimal planner | team |
| 2026-10-09 | Proposal | No human-subject survey; ETH/UCY as the human reference | Ethics approval unlikely within the course | team |
| 2026-10-19 | Plan | Live Gazebo + HuNavSim demo is a required deliverable | Team decision | team |
| 2026-10-25 | T1.3 | Each member works in their own course VM copy (eecsvm 4421), set to 12 GB RAM and 6 CPUs | Course image already has Ubuntu 22.04 and ROS 2 Humble; the 4 GB default is too small for Gazebo, Nav2 and an SLM together | Kumar |
| 2026-10-25 | T1.3 | Gazebo Sim 6 (Fortress) comes from ros-humble-ros-gz; no OSRF repository | ros-gz already installs a working Fortress (6.18.0); one package source avoids version clashes | Kumar |
| | T1.5 | Corridor length and width: | | |
| | T1.9 | A0 decision interval and perception radius (starting values): | | |
| | T1.9 | Waypoint look-ahead and sideways offset (starting values): | | |
| | T2.1 | Seed ranges: tuning 1 to 10, final 101 to 120 | Never overlap | |
| | T2.1 | HuNavSim behaviours used (threatening excluded?): | | |
| | T2.2 | B2 choice (Social Force or ORCA): | | |
| | T2.4 | Trajectory-intersection horizon and distance threshold: | | |
| | T2.5 | ETH/UCY encounter filters and window length: | | |
| 2026-10-27 | Process | Squash and merge only; PR title (task ID first) is the commit message; delete merged branches with git branch -D | One commit per task on main; review-fix commits stay in the PR | team |
