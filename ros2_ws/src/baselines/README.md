# Baselines (member_3)

- **B1:** Nav2 with `SmacPlanner2D`, the MPPI controller and `nav2_social_costmap_plugin` in the costmaps, no SLM (T1.6). Config: `configs/b1_nav2.yaml`.
- **B2:** a Social Force Model controller built on `lightsfm`, or ORCA through `Python-RVO2`, whichever integrates more easily after a two-day spike (T2.2). Log the choice in `DECISIONS.md`. Config: `configs/b2.yaml`.

Both baselines read the same pedestrian states and goal as the SLM conditions, and get the same small tuning budget (T4.3).
