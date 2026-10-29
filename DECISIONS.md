# Decisions

Log every design decision here **before** looking at results that depend on it: thresholds, starting values, tool choices, scope cuts. The report cites this file.

| Date | Task | Decision | Reason | Who |
| --- | --- | --- | --- | --- | --- |
| 2026-10-09 | Proposal | Two scenarios only: same direction (S1) and opposite direction (S2) | Professor's advice to limit scope | team |
| 2026-10-09 | Proposal | Decision options LEFT, RIGHT, STRAIGHT | Professor's suggested minimal planner | team |
| 2026-10-09 | Proposal | No human-subject survey; ETH/UCY as the human reference | Ethics approval unlikely within the course | team |
| 2026-10-19 | Plan | Live Gazebo + HuNavSim demo is a required deliverable | Team decision | team |
| 2026-10-29 | T1.5 | Corridor 20 m x 3.0 m; S1 agents at x 5.0 and 8.0 (+x, 0.4 m/s); S2 agents at x 16.5 and 14.0 (-x, 0.6 m/s); cyclic_goals: true with goal_radius 1.2 m at x 3.5 and 16.5; S2 init_pose heading h=0.0; overhead camera disabled in base world | Cyclic patrol prevents kinematic wall drift; 1.2m goal radius ensures capture across corridor width; h=0.0 avoids Gazebo Fortress TrajectoryPose 180° frame rotation bug; camera disabled to keep RTF > 0.65 in VM without GPU | Tirth |
| 2026-10-29 | T1.7 | Pausing Gazebo Fortress causes HuNavSim agents to teleport on resume due to wall-clock integration; Phase 1 adopts proposal fallback (continuous execution / async evaluation without GUI pause) | HuNavSim v2.0 integrates using system clock rather than /clock | Tirth |
| | T1.9 | A0 decision interval and perception radius (starting values): | | |
| | T1.9 | Waypoint look-ahead and sideways offset (starting values): | | |
| | T2.1 | Seed ranges: tuning 1 to 10, final 101 to 120 | Never overlap | |
| | T2.1 | HuNavSim behaviours used (threatening excluded?): | | |
| | T2.2 | B2 choice (Social Force or ORCA): | | |
| | T2.4 | Trajectory-intersection horizon and distance threshold: | | |
| | T2.5 | ETH/UCY encounter filters and window length: | | |
