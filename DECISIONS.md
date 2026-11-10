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
| 2026-10-30 | T1.6a | B1 planner: SmacPlanner2D, tolerance 0.5 (NavFn default kept), allow_unknown true | Plan specifies Smac; tolerance kept from the Nav2 default config until tuning | Huiling |
| | T1.6a | B1 controller: MPPI from the Humble README example, batch_size 1000 (example uses 2000), 20 Hz, model_dt 0.05 | VM has no GPU and RTF is already ~0.65; model_dt = 1 / controller frequency per the README | Huiling |
| | T1.6a | Starting max speed 0.8 m/s (MPPI vx_max and velocity_smoother); reverse -0.35 m/s; max turn rate 1.0 rad/s in both | S1 people walk at 0.4 m/s (T1.5 starting value). From x=1, the robot catches agent1 at x=9 with 0.8 m/s but only at x=21 (outside the corridor) with 0.5 m/s. All conditions should share this limit; open to change before tuning (Nov 11) | Huiling |
| | T1.6a | Local costmap 5 x 5 m (default 3 x 3) | MPPI horizon 56 x 0.05 s = 2.8 s at 0.8 m/s reaches 2.24 m, so the costmap needs at least 4.5 m width | Huiling |
| | T1.6a | Social layer in both costmaps with README defaults, including use_passing: True | Plan says to follow the plugin README. use_passing adds cost on one side of each person and biases B1's passing side, which H1 measures | Huiling |
| 2026-11-04 | T1.6a | Social layer amplitude 254.0 in both costmaps, instead of the README default 255.0 | 254 is LETHAL and 255 is NO_INFORMATION. The plugin truncates its Gaussian value to an integer, so with 255 a cell becomes NO_INFORMATION whenever a person's centre falls exactly on it, and with allow_unknown true the planner could then route through that person. With 254 the value never reaches 255; the cells at a person's centre truncate to 253 (INSCRIBED, shown cyan in RViz), which Nav2 treats as a collision for our circular robot_radius footprint, so B1 still never plans through a person. 254 also matches the plugin's own [0, 254] comment | Huiling |
| | T1.6a | RViz check in the T1.5 corridor (S2) with static TFs map -> odom and odom -> base_link at x=1, instead of M1 | M1 is on hold. S2 pedestrians walk past the robot box, and the static TFs stand in for the placeholder robot's odometry | Huiling |
| 2026-11-10 | T1.6b | Robot in corridor.sdf: differential drive, body radius 0.22 m, wheels 0.05 m radius and 0.36 m apart, max linear acceleration 1.0 m/s^2 | The body radius matches robot_radius in configs/b1_nav2.yaml, so the costmaps and the simulated body agree | Huiling |
| | T1.6b | Robot pose from Gazebo's OdometryPublisher (true world pose), not DiffDrive's wheel odometry | The proposal uses simulator ground truth. DiffDrive's odometry starts at (0, 0) where the robot spawns, so with the wrapper's identity map -> odom it would be off by the spawn position (1 m), and T2.1's seeded start offsets would change that error every run | Huiling |
| | T1.6b | No laser. Walls come from a corridor map generated by sim/maps/make_corridor_map.py from corridor.sdf; both costmaps use static_layer, inflation_layer and social_layer | gpu_lidar crashes the Gazebo GUI on the VM (a second "sun" light; reproduced twice, gone once the lidar was removed). The walls are fixed and known, which matches "simulator ground truth; no perception pipeline", and dropping the lidar saves rendering CPU (RTF, issue #9). A0 should use the same setup so the comparison stays fair | Huiling |
| | T1.6b | nav2_social_costmap_plugin patched: current_ = true at the start of updateCosts (sim/patches/nav2_social_costmap_plugin_humble.patch) | Without it, the layer returns early when /people is empty and never reports itself current, so Nav2 waits forever with no error | Huiling |
| | T1.6b | No /people relay | HuNavSim publishes people_msgs/People on /people. People are in the map frame and reach the local costmap through the static map -> odom, so the wall-clock stamps cause no TF errors (0 extrapolation warnings over a full S1 run, and the social cost shows in the local costmap) | Huiling |
| | T1.6b | The empty-corridor check runs Gazebo on corridor.sdf without HuNavSim (sim/launch_empty.sh), with goals sent by ros2 action send_goal | The check is about navigation alone. Sending goals from the command line gives the same goals every run, so the reviewer can repeat it exactly | Huiling |
