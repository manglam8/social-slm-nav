# Decisions

Log every design decision here **before** looking at results that depend on it: thresholds, starting values, tool choices, scope cuts. The report cites this file.

| Date | Task | Decision | Reason | Who |
| --- | --- | --- | --- | --- |
| 2026-10-09 | Proposal | Two scenarios only: same direction (S1) and opposite direction (S2) | Professor's advice to limit scope | team |
| 2026-10-09 | Proposal | Decision options LEFT, RIGHT, STRAIGHT | Professor's suggested minimal planner | team |
| 2026-10-09 | Proposal | No human-subject survey; ETH/UCY as the human reference | Ethics approval unlikely within the course | team |
| 2026-10-19 | Plan | Live Gazebo + HuNavSim demo is a required deliverable | Team decision | team |
| | T1.5 | Corridor length and width: | | |
| | T1.9 | A0 decision interval and perception radius (starting values): | | |
| | T1.9 | Waypoint look-ahead and sideways offset (starting values): | | |
| | T2.1 | Seed ranges: tuning 1 to 10, final 101 to 120 | Never overlap | |
| | T2.1 | HuNavSim behaviours used (threatening excluded?): | | |
| | T2.2 | B2 choice (Social Force or ORCA): | | |
| | T2.4 | Trajectory-intersection horizon and distance threshold: | | |
| | T2.5 | ETH/UCY encounter filters and window length: | | |
| 2026-10-25 | T1.5 | Corridor 20 m x 3.0 m; S1: 2 agents at x 5 and 7, +x, 0.4 m/s; S2: 2 agents at x 18 and 16, -x, 1.0 m/s; cyclic_goals false; overhead camera at 14 m, 640x360 | Starting values: wide enough for two people to pass; S1 slower than the robot; single pass so people do not return toward the robot; lower camera resolution for the VM without GPU | Kumar |
