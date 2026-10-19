"""A0 decision node (T1.9): one-line prompt, one-word answer, waypoint to Nav2.

Starting point only. Assumptions to verify in Week 1 and log in DECISIONS.md:
- pedestrians arrive as people_msgs/People (what nav2_social_costmap_plugin reads);
  if HuNavSim publishes something else, add a relay node (T1.6);
- pedestrian positions and robot odometry share one frame (true in simulation if
  odom is not drifting; switch to a TF lookup if not);
- the Gazebo world name below matches `ign service -l | grep control`.
"""
from __future__ import annotations

import json
import math
import threading

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses
from nav_msgs.msg import Odometry
from people_msgs.msg import People
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String

from decision_node.ollama_client import A0_SCHEMA, ask
from decision_node.prompts import Person, a0_prompt, nearest
from decision_node.waypoints import decision_to_waypoint
from run_harness.world_control import PausedWorld


def _yaw(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class A0Node(Node):
    def __init__(self):
        super().__init__("a0_decision_node")
        p = self.declare_parameter
        self.model = p("model", "qwen2.5:0.5b").value
        self.interval_s = p("interval_s", 2.0).value          # starting value
        self.radius_m = p("radius_m", 10.0).value             # starting value
        self.lookahead_m = p("lookahead_m", 3.0).value        # starting value
        self.offset_m = p("offset_m", 0.8).value              # starting value
        self.phase = p("phase", 1).value                      # 1 = pause world, 2 = moving
        self.world = p("world_name", "TODO_world_name").value
        self.ollama_url = p("ollama_url", "http://localhost:11434").value
        people_topic = p("people_topic", "/people").value
        odom_topic = p("odom_topic", "/odom").value

        self.pose = None          # (x, y, yaw, vx)
        self.people = []          # list of (pid, x, y, vx, vy) in the world frame
        self.busy = False
        self.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self.create_subscription(People, people_topic, self._on_people, 10)
        self.pub = self.create_publisher(String, "slm_decision", 10)
        self.nav = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")
        self.create_timer(self.interval_s, self._tick)

    def _on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, _yaw(q),
                     msg.twist.twist.linear.x)

    def _on_people(self, msg: People):
        self.people = [(i, pp.position.x, pp.position.y, pp.velocity.x, pp.velocity.y)
                       for i, pp in enumerate(msg.people)]

    def _robot_frame(self) -> list[Person]:
        x, y, yaw, v = self.pose
        c, s = math.cos(-yaw), math.sin(-yaw)
        out = []
        for pid, px, py, pvx, pvy in self.people:
            dx, dy = px - x, py - y
            rx, ry = c * dx - s * dy, s * dx + c * dy
            rvx, rvy = c * pvx - s * pvy, s * pvx + c * pvy
            out.append(Person(pid, rx, ry, rvx, rvy))
        return out

    def _tick(self):
        if self.pose is None or self.busy:
            return
        target = nearest(self._robot_frame(), self.radius_m)
        if target is None:
            return
        prompt = a0_prompt(target)
        if self.phase == 1:
            self._decide(prompt)          # blocking on purpose: the world is paused
        else:
            self.busy = True
            threading.Thread(target=self._decide, args=(prompt,), daemon=True).start()

    def _decide(self, prompt: str):
        try:
            with PausedWorld(self.world, enabled=(self.phase == 1)) as pw:
                reply = ask(self.model, prompt, A0_SCHEMA, url=self.ollama_url)
            decision = reply.parsed["decision"] if reply.valid else None
            self.pub.publish(String(data=json.dumps({
                "t": self.get_clock().now().nanoseconds / 1e9,
                "phase": self.phase, "paused_ok": pw.ok, "model": self.model,
                "prompt": prompt, "raw": reply.raw, "decision": decision,
                "valid": reply.valid, "wall_s": reply.wall_s,
                "total_duration_s": reply.total_duration_s, "error": reply.error,
            })))
            if decision is not None:
                self._send(decision)
        finally:
            self.busy = False

    def _send(self, decision: str):
        x, y, yaw, _ = self.pose
        wx, wy, wyaw = decision_to_waypoint(decision, x, y, yaw, self.lookahead_m, self.offset_m)
        goal = NavigateThroughPoses.Goal()
        ps = PoseStamped()
        ps.header.frame_id = "map"
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = wx, wy
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(wyaw / 2), math.cos(wyaw / 2)
        goal.poses = [ps]  # TODO (T1.9): append the corridor goal so the robot continues afterwards
        if self.nav.wait_for_server(timeout_sec=1.0):
            self.nav.send_goal_async(goal)
        else:
            self.get_logger().warn("navigate_through_poses action server not available")


def main():
    rclpy.init()
    node = A0Node()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
