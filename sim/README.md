# Simulation (member_1)

- `worlds/`: the corridor world (T1.5). Record length and width in `DECISIONS.md`.
- `scenarios/`: generated per-seed parameter files (T2.1), built with `seed_generator.py`:
  ```bash
  python3 sim/seed_generator.py --scenario S2 --seed 101 --out sim/scenarios/S2/101.yaml
  ```
- The conversion from these parameters into HuNavSim's agent YAML is TODO once T1.4 shows the wrapper's format.
- Overhead camera: a fixed camera covering the whole corridor (T1.5, T3.5).

S1: pedestrians ahead of the robot walking the same way, slower than the robot.
S2: pedestrians from the far end walking toward the robot.

## Corridor and scenarios (T1.5, Oct 29, 2026, Tirth)

### Run

    bash sim/launch_corridor.sh S1      # or S2

Needs HuNavSim built as in `docs/install.md` (T1.4) plus the wrapper patch below. The launcher sets the environment the wrapper's launch file needs, bridges `/clock` into ROS, ignores phantom obstacles, and stops the bridge on Ctrl+C.

### One-time setup on a new machine

    # 1. Apply our fixes to the HuNavSim Fortress wrapper, then rebuild it
    cd ~/hunav_ws/src/hunav_gazebo_fortress_wrapper && git apply ~/social-slm-nav/sim/patches/hunav_gazebo_fortress_wrapper_v2.0.patch
    # 2. Link our world, scenarios and behaviour trees into the wrapper
    W=~/hunav_ws/src/hunav_gazebo_fortress_wrapper
    ln -sf ~/social-slm-nav/sim/worlds/corridor.sdf $W/worlds/corridor.sdf
    ln -sf ~/social-slm-nav/sim/scenarios/corridor_s1.yaml $W/scenarios/corridor_s1.yaml
    ln -sf ~/social-slm-nav/sim/scenarios/corridor_s2.yaml $W/scenarios/corridor_s2.yaml
    for f in ~/social-slm-nav/sim/behavior_trees/*.xml; do ln -sf $f $W/behavior_trees/$(basename $f); done
    cd ~/hunav_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-select hunav_gazebo_fortress_wrapper

(If the T1.4 CMake edit was already made by hand, `git apply` refuses; in that case run `git checkout CMakeLists.txt` in the wrapper folder first.)

### Files

- `worlds/corridor.sdf`: 20 m x 3.0 m corridor along +x (x: 0 to 20, y: -1.5 to 1.5), walls 2 m high, placeholder model "robot" at (1, 0) for T1.6 to replace under the same name. Segmented collision boxes on end walls prevent SFM point penetration. Overhead camera commented out in base SDF to preserve RTF on VM CPUs without GPU.
- `scenarios/corridor_s1.yaml`: S1 agents start at x=5.0 and x=8.0 (+x), walking at 0.25 m/s with cyclic waypoints at x=4.5 and x=16.5 (`goal_radius: 1.2`).
- `scenarios/corridor_s2.yaml`: S2 agents start at x=16.5 and x=14.0 (-x), walking at 0.5 m/s with cyclic waypoints at x=3.5 and x=16.5 (`goal_radius: 1.2`, heading `h: 0.0`).
- `behavior_trees/corridor_s{1,2}__agent_{1,2}_bt.xml`: generated from the café agent tree with its goals replaced (HuNavSim loads `<yaml_base_name>__agent_<id>_bt.xml` from the wrapper's source folder).
- `patches/hunav_gazebo_fortress_wrapper_v2.0.patch`: our two fixes to the wrapper (empty goal segfault fix).

### Findings

- The HuNavSim world generator always inserts the Physics, Sensors (render engine ogre), UserCommands and SceneBroadcaster systems, plus a `<physics>` block with a 1 ms step and `real_time_update_rate 1000`. Base worlds must not declare these systems: declaring them twice loaded two Sensors systems and crashed Gazebo (OGRE "scene node agent1 already exists", exit 134) with the real-time factor near 0.
- Wrapper bug (patched): `HuNavSystemPluginIGN::PreUpdate` reads `a.goals[0]` for every agent every 1000 updates (unused debug code). With `cyclic_goals false` an agent's goal list is empty after its final goal, and Gazebo segfaulted (exit 139) about 3.5 min into S1. The patch skips agents with no goals.
- Gazebo Fortress TrajectoryPose frame: Setting heading `h: 3.1416` in `init_pose` inverts the actor's trajectory pose frame in Gazebo Fortress. Setting `h: 0.0` allows the SFM goal direction to steer the agent without flipping the 3D visual coordinates.
- Goal capture tolerance: The default `goal_radius: 0.4` (plus 0.1 tolerance) creates a narrow 0.5 m capture zone that agents can bypass when squeezed away from waypoints by obstacle repulsion. Increasing `goal_radius` to `1.2 m` guarantees waypoint transition across the full 3.0 m corridor width.
- Real-time factor and wall-clock scaling: HuNavSim integrates agent motion using real-world elapsed wall-clock time rather than `/clock`. At VM RTF ~0.47, pedestrians configured at 0.4 m/s move at ~0.85 m/s in simulation time (faster than the robot's 0.8 m/s maximum). Setting S1 `max_vel` to 0.25 m/s keeps the simulated speed (~0.53 m/s) below the robot limit, ensuring overtaking can occur.
- Overhead camera software rendering: Running `overhead_camera` inside the VM without GPU acceleration collapsed RTF to < 0.001. Commenting out the camera in `corridor.sdf` restored and maintained RTF > 0.65.
- The plugin treats entities without box/sphere/cylinder geometry as a 0.35 m obstacle at their centre. The launcher ignores `corridor_walls`, `overhead_camera`, `ground_plane`, and `sun` by name; individual wall collision boxes remain active obstacles.

### Status (T1.5 Review Addressed)

- **S1 (Overtaking / Same Direction): PASS**
  - Agents spawn at x=5.0 and x=8.0, walk forward toward x=16.5 at 0.25 m/s.
  - Waypoints at x=16.5 and x=4.5 with `goal_radius: 1.2` ensure cyclic turnaround inside the corridor without escaping or wall collisions.
  - Effective simulation speed under RTF ~0.47 is ~0.53 m/s, leaving headroom for the 0.8 m/s robot to overtake.
- **S2 (Passing / Opposite Direction): PASS**
  - Agents spawn at x=16.5 and x=14.0, walk toward the robot (-x) at 0.5 m/s.
  - Heading set to `h: 0.0` prevents Gazebo Fortress from inverting the 3D actor trajectory frame.
  - Waypoints at x=3.5 and x=16.5 with `goal_radius: 1.2` ensure cyclic turnaround inside the corridor.
- **Wall Clearance:**
  - `obstacle_force_factor` tuned to 8.0 and `social_force_factor` to 3.0 to keep agents off the walls and clear of each other.
- **RTF Performance:**
  - Overhead camera disabled in base SDF, keeping VM RTF stable without freezing or crashing.
