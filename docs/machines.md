# Machines (T1.2)

Fill one row per machine we can use. Paste the raw outputs below the table.

| Name | Owner / access | OS (`lsb_release -a`) | GPU (`nvidia-smi`) | RAM (`free -h`) | Free disk (`df -h`) | Used for |
| --- | --- | --- | --- | --- | --- | --- |
| ea04 host -> VM 4421 | Kumar (eecsvm) | Ubuntu 22.04.5 | not checked (VirtualBox) | 11 GiB (12288 MB set), 6 CPUs | 17 GB of 39 GB after install | T1.3 install |

## Measured storage (for the professor, due Oct 21)

Measure, do not guess (`du -sh <path>`).

| Item | Path | Size |
| --- | --- | --- |
| ROS 2 + Gazebo install | /opt/ros/humble, Gazebo packages | 366 MB in /opt/ros/humble; / grew about 1 GB (df rounded) |
| Workspace (built) | ros2_ws/ | |
| Ollama models | ~/.ollama/models | |
| One 60 s run (bag + video) | runs/... | |
| Planned final runs (see docs/evaluation_protocol.md) | count x per-run size | |
| **Total requested** | | |
