"""Run logger (T1.10): robot and pedestrian states on simulation time, plus every SLM decision.

Writes into the run folder given by the `out_dir` parameter:
  trajectory.csv   t, entity, x, y, vx, vy, yaw   (entity "robot" or the person's name)
  decisions.jsonl  one /slm_decision message per line, unchanged

Rows are sampled by a timer on simulation time (`rate_hz`, default 10), not per message:
/people arrives at about 620 Hz with wall-clock stamps (T1.4 log), so every row uses
the latest message received and the simulation time at which it was sampled. While the
world is paused (phase 1), simulation time stops, so no rows are written.
"""
from __future__ import annotations

import csv
import math
import os

import rclpy
import rclpy.executors
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

try:  # people_msgs comes from ~/hunav_ws
    from people_msgs.msg import People
except ImportError:  # pragma: no cover - only without HuNavSim sourced
    People = None


def yaw_from_quaternion(z: float, w: float, x: float = 0.0, y: float = 0.0) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class RunLogger(Node):
    def __init__(self) -> None:
        super().__init__("run_logger")
        self.out_dir = self.declare_parameter("out_dir", "").value
        rate = float(self.declare_parameter("rate_hz", 10.0).value)
        if not self.out_dir:
            raise SystemExit("run_logger: set -p out_dir:=<run folder>")
        os.makedirs(self.out_dir, exist_ok=True)
        self._traj_f = open(os.path.join(self.out_dir, "trajectory.csv"), "w", newline="")
        self._traj = csv.writer(self._traj_f)
        self._traj.writerow(["t", "entity", "x", "y", "vx", "vy", "yaw"])
        self._dec_f = open(os.path.join(self.out_dir, "decisions.jsonl"), "w")
        self.odom: Odometry | None = None
        self.people = None
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        if People is None:
            self.get_logger().error("people_msgs not found: source ~/hunav_ws first")
        else:
            self.create_subscription(People, "/people", self._on_people, 10)
        self.create_subscription(String, "/slm_decision", self._on_decision, 50)
        self.create_timer(1.0 / rate, self._sample)
        self.get_logger().info(f"logging to {self.out_dir} at {rate} Hz simulation time")

    def _on_odom(self, msg: Odometry) -> None:
        self.odom = msg

    def _on_people(self, msg) -> None:
        self.people = msg

    def _on_decision(self, msg: String) -> None:
        self._dec_f.write(msg.data.replace("\n", " ") + "\n")
        self._dec_f.flush()

    def _sample(self) -> None:
        t = self.get_clock().now().nanoseconds / 1e9
        if self.odom is not None:
            p, q, v = self.odom.pose.pose.position, self.odom.pose.pose.orientation, self.odom.twist.twist.linear
            yaw = yaw_from_quaternion(q.z, q.w, q.x, q.y)
            # Odometry twist is in the robot frame; rotate to the map frame (map -> odom is identity here).
            vx = v.x * math.cos(yaw) - v.y * math.sin(yaw)
            vy = v.x * math.sin(yaw) + v.y * math.cos(yaw)
            self._traj.writerow([f"{t:.3f}", "robot", f"{p.x:.4f}", f"{p.y:.4f}",
                                 f"{vx:.4f}", f"{vy:.4f}", f"{yaw:.4f}"])
        if self.people is not None:
            for person in self.people.people:
                self._traj.writerow([f"{t:.3f}", person.name, f"{person.position.x:.4f}",
                                     f"{person.position.y:.4f}", f"{person.velocity.x:.4f}",
                                     f"{person.velocity.y:.4f}", ""])
        self._traj_f.flush()

    def close(self) -> None:
        self._traj_f.close()
        self._dec_f.close()


def main() -> None:
    rclpy.init()
    node = RunLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
