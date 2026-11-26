# Simulation (member_1)

- `worlds/`: the corridor world (T1.5). Record length and width in `DECISIONS.md`.
- `scenarios/`: generated per-seed parameter files (T2.1), built with `seed_generator.py`:
  ```bash
  python3 sim/seed_generator.py --scenario S2 --seed 101 --out sim/scenarios/S2/101.yaml
  ```
- The conversion from these parameters into HuNavSim's agent YAML will be implemented in task T2.1.
- Overhead camera: a fixed camera covering the whole corridor (T1.5, T3.5). Disabled in base world to preserve RTF on VM without GPU.

S1: pedestrians ahead of the robot walking the same way, slower than the robot.
S2: pedestrians from the far end walking toward the robot.

## Corridor and scenarios (T1.5, Oct 29, 2026, Tirth)

### Run

    bash sim/launch_corridor.sh S1      # or S2

Needs HuNavSim built as in `docs/install.md` (T1.4) plus the wrapper patch below. The launcher sources `sim/hunav_env.sh`, bridges `/clock` into ROS, ignores phantom obstacles, and stops the bridge on Ctrl+C. In any secondary terminal (e.g. for `ros2 topic echo`), source `sim/hunav_env.sh` first:

    source sim/hunav_env.sh

### One-time setup on a new machine

    # 1. Apply our fixes to the HuNavSim Fortress wrapper, then rebuild it
    cd ~/hunav_ws/src/hunav_gazebo_fortress_wrapper && git apply ~/social-slm-nav/sim/patches/hunav_gazebo_fortress_wrapper_v2.0.patch && git apply ~/social-slm-nav/sim/patches/hunav_gazebo_fortress_wrapper_T1.7_stamp.patch
    # 2. Link our world, scenarios and behaviour trees into the wrapper
    W=~/hunav_ws/src/hunav_gazebo_fortress_wrapper
    ln -sf ~/social-slm-nav/sim/worlds/corridor.sdf $W/worlds/corridor.sdf
    ln -sf ~/social-slm-nav/sim/worlds/corridor_holo.sdf $W/worlds/corridor_holo.sdf  # Nov 25: needed, see sim/launch_corridor.sh
    ln -sf ~/social-slm-nav/sim/scenarios/corridor_s1.yaml $W/scenarios/corridor_s1.yaml
    ln -sf ~/social-slm-nav/sim/scenarios/corridor_s2.yaml $W/scenarios/corridor_s2.yaml
    ln -sf ~/social-slm-nav/sim/scenarios/corridor_s3.yaml $W/scenarios/corridor_s3.yaml  # only for a manual launch; run_one.sh passes the seeded file by path
    # Each scenario also needs one behaviour tree per agent, behavior_trees/<scenario>__agent_<id>_bt.xml (the loop below links them all; rerun it after adding a scenario)
    for f in ~/social-slm-nav/sim/behavior_trees/*.xml; do ln -sf $f $W/behavior_trees/$(basename $f); done
    cd ~/hunav_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-select hunav_gazebo_fortress_wrapper

(If the T1.4 CMake edit was already made by hand, `git apply` refuses; in that case run `git checkout CMakeLists.txt` in the wrapper folder first.)

### Files

- `worlds/corridor.sdf`: 20 m x 3.0 m corridor along +x (x: 0 to 20, y: -1.5 to 1.5), walls 2 m high, placeholder model "robot" at (1, 0) for T1.6 to replace under the same name. Segmented collision boxes on end walls prevent SFM point penetration. Overhead camera commented out in base SDF to preserve RTF on VM CPUs without GPU.
- `scenarios/corridor_s1.yaml`: S1 agents start at x=5.0 and x=8.0 (+x), walking at 0.25 m/s with cyclic waypoints at x=4.5 and x=16.5 (`goal_radius: 1.2`).
- `scenarios/corridor_s2.yaml`: S2 agents start at x=16.5 and x=14.0 (-x), walking at 0.5 m/s with cyclic waypoints at x=3.5 and x=16.5 (`goal_radius: 1.2`, heading `h: 0.0`).
- `scenarios/corridor_s3.yaml` (Nov 24, "squeeze"): one walker at 0.25 m/s in the middle (x=6, +x) and two people side by side at y=+/-0.5 at 0.5 m/s (x=17, -x). They meet the robot around x=9-11, so it cannot keep 1.2 m to everyone.
- `behavior_trees/corridor_s{1,2}__agent_{1,2}_bt.xml`: generated from the café agent tree with its goals replaced (HuNavSim loads `<yaml_base_name>__agent_<id>_bt.xml` from the wrapper's source folder).
- `patches/hunav_gazebo_fortress_wrapper_v2.0.patch`: our fix to the wrapper (empty goal segfault fix).
- `sim/hunav_env.sh`: sets required Gazebo Fortress plugin and resource paths.

### Findings

- The HuNavSim world generator always inserts the Physics, Sensors (render engine ogre), UserCommands and SceneBroadcaster systems, plus a `<physics>` block with a 1 ms step and `real_time_update_rate 1000`. Base worlds must not declare these systems: declaring them twice loaded two Sensors systems and crashed Gazebo (OGRE "scene node agent1 already exists", exit 134) with the real-time factor near 0.
- Wrapper bug (patched): `HuNavSystemPluginIGN::PreUpdate` reads `a.goals[0]` for every agent every 1000 updates (unused debug code). With `cyclic_goals false` an agent's goal list is empty after its final goal, and Gazebo segfaulted (exit 139) about 3.5 min into S1. The patch skips agents with no goals.
- Gazebo Fortress TrajectoryPose frame: Setting heading `h: 3.1416` in `init_pose` inverts the actor's trajectory pose frame in Gazebo Fortress. Setting `h: 0.0` allows the SFM goal direction to steer the agent without flipping the 3D visual coordinates.
- Goal capture tolerance: The default `goal_radius: 0.4` (plus 0.1 tolerance) creates a narrow 0.5 m capture zone that agents can bypass when squeezed away from waypoints by obstacle repulsion. Increasing `goal_radius` to `1.2 m` guarantees waypoint transition across the full 3.0 m corridor width.
- Real-time factor and wall-clock scaling: HuNavSim integrates agent motion using real-world elapsed wall-clock time rather than `/clock`. At VM RTF ~0.47, pedestrians configured at 0.4 m/s move at ~0.85 m/s in simulation time (faster than the robot's 0.8 m/s maximum). Setting S1 `max_vel` to 0.25 m/s keeps the simulated speed (~0.53 m/s) below the robot limit, ensuring overtaking can occur.
- Overhead camera software rendering: Running `overhead_camera` inside the VM without GPU acceleration collapsed RTF to < 0.001. Commenting out the camera in `corridor.sdf` restored and maintained RTF > 0.65.
- The plugin treats entities without box/sphere/cylinder geometry as a 0.35 m obstacle at their centre. The launcher ignores `corridor_walls`, `overhead_camera`, `ground_plane`, and `sun` by name; individual wall collision boxes remain active obstacles.

### Check Outputs (VM 4421: 12 GB, 6 CPUs, no GPU)

#### S1 Check Outputs
```
$ /people positions during S1 patrol
- name: agent2
    x: 8.97, y: 0.63
- name: agent1
    x: 6.89, y: -0.75
== after reaching end waypoint (patrol turn-round)
- name: agent2
    x: 16.85, y: -0.23
- name: agent1
    x: 12.60, y: -0.11
```

#### S2 Check Outputs
```
$ ros2 topic echo /people --once
- name: agent2
  position:
    x: 6.521657696552863
    y: -0.13269207880754544
  velocity:
    x: -0.4251537024974823
    y: -0.42337262630462646
- name: agent1
  position:
    x: 9.520390219876264
    y: 0.12387435633496975
  velocity:
    x: -0.42517831921577454
    y: 0.4233478605747223
== patrol turnaround (/people echo when agents reverse)
- name: agent2
    x: 16.037377851209207
    y: -0.270424169516552
  velocity:
    x: -0.4265140891075134
    y: 0.42200207710266113
- name: agent1
    x: 11.432472825053932
    y: -0.29374100049704305
  velocity:
    x: 0.422176718711853
    y: -0.4263412058353424
```

### Status

- [x] Both scenarios launch with one command each (`bash sim/launch_corridor.sh S1` and `S2`).
- [x] Pedestrians walk end to end without getting stuck or escaping the corridor (turnaround now intended by cyclic patrol waypoints).
- [x] No freeze or crash in 5+ min runs in either scenario (freeze resolved by removing software-rendered camera).
- [ ] Overhead camera: disabled in base SDF to preserve RTF on VM CPUs without GPU; `/overhead_camera` topic is inactive in default runs.

**Known Limitations (tracked in separate issues):**
- **Wall Clearance & Avoidance:** `obstacle_force_factor` tuned to 8.0 prevents wall clipping in normal running. However, pedestrians do not avoid each other (bodies overlap when meeting head-on; tracked in [#10](https://github.com/manglam8/social-slm-nav/issues/10)).
- **RTF & Effective Speed:** Overhead camera disabled to prevent software rendering collapse. However, VM RTF varies (~0.1 to 0.8) depending on VM host load, meaning simulation-time pedestrian speed scales with system clock (tracked in [#9](https://github.com/manglam8/social-slm-nav/issues/9)).
