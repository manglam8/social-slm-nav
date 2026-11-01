# Simulation (member_1)

- `worlds/`: the corridor world (T1.5). Record length and width in `DECISIONS.md`.
- `scenarios/`: generated per-seed parameter files (T2.1), built with `seed_generator.py`:
  ```bash
  python3 sim/seed_generator.py --scenario S2 --seed 101 --out sim/scenarios/S2/101.yaml
  ```
- Overhead camera: a fixed camera covering the whole corridor (disabled in base world to preserve RTF).

S1: pedestrians ahead of the robot walking the same way, slower than the robot.
S2: pedestrians from the far end walking toward the robot.

## Corridor and scenarios (T1.5, Oct 29, 2026, Tirth)

### Run

    bash sim/launch_corridor.sh S1      # or S2

### Files

- `worlds/corridor.sdf`: 20 m x 3.0 m corridor along +x (x: 0 to 20, y: -1.5 to 1.5), walls 2 m high, placeholder model "robot" at (1, 0).
- `scenarios/corridor_s1.yaml`: S1 agents start at x=5.0 and x=8.0 (+x), walking at 0.25 m/s with cyclic waypoints at x=4.5 and x=16.5.
- `scenarios/corridor_s2.yaml`: S2 agents start at x=16.5 and x=14.0 (-x), walking at 0.5 m/s with cyclic waypoints at x=3.5 and x=16.5, heading h=0.0.

### Status (T1.5 review addressed)

- **S1 (Overtaking):** Configured with cyclic waypoints at x=4.5 and x=16.5 with `goal_radius: 1.2`. Speed set to 0.25 m/s so effective simulation speed under RTF ~0.47 is ~0.53 m/s, well below the robot's 0.8 m/s maximum.
- **S2 (Passing):** Configured with cyclic waypoints at x=3.5 and x=16.5 with `goal_radius: 1.2` and heading `h: 0.0`.
- **Wall clearance:** `obstacle_force_factor` tuned to 8.0 and `social_force_factor` to 3.0 to keep agents away from walls and each other.
- **RTF Performance:** Overhead camera disabled in base SDF, keeping CPU RTF stable without crashes.
