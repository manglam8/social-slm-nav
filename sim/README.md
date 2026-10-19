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
