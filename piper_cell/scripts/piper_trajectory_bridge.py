#!/usr/bin/env python3
"""FollowJointTrajectory action server -> streams interpolated joint positions to the PiPER driver."""
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState


class PiperTrajectoryBridge(Node):
    def __init__(self):
        super().__init__("piper_trajectory_bridge")
        self.declare_parameter("rate", 50.0)                 # Hz, command stream rate
        self.declare_parameter("goal_tolerance", 0.02)       # rad, final position check
        self.declare_parameter("settle_timeout", 3.0)        # s
        self.declare_parameter("command_topic", "/joint_ctrl_single")
        self.pub = self.create_publisher(JointState, self.get_parameter("command_topic").value, 10)
        self.current = {}
        self.create_subscription(JointState, "/joint_states", self.on_state, 10)
        self.server = ActionServer(
            self, FollowJointTrajectory, "piper_arm_controller/follow_joint_trajectory",
            execute_callback=self.execute,
            goal_callback=lambda goal: GoalResponse.ACCEPT,
            cancel_callback=lambda goal: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        self.get_logger().info("PiPER trajectory bridge ready.")

    def on_state(self, msg):
        for n, p in zip(msg.name, msg.position):
            self.current[n] = p

    def send(self, names, q):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(names)
        msg.position = list(q)
        self.pub.publish(msg)

    def execute(self, goal_handle):
        traj = goal_handle.request.trajectory
        names, pts = traj.joint_names, traj.points
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in pts]
        dt = 1.0 / self.get_parameter("rate").value
        result = FollowJointTrajectory.Result()

        start, i = time.monotonic(), 0
        while True:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return result
            t = time.monotonic() - start
            while i < len(pts) - 1 and times[i + 1] <= t:
                i += 1
            if i >= len(pts) - 1:
                self.send(names, pts[-1].positions)
                break
            a = (t - times[i]) / max(times[i + 1] - times[i], 1e-6)
            q = [p0 + a * (p1 - p0) for p0, p1 in zip(pts[i].positions, pts[i + 1].positions)]
            self.send(names, q)
            time.sleep(dt)

        # Wait until the real arm has arrived
        tol = self.get_parameter("goal_tolerance").value
        deadline = time.monotonic() + self.get_parameter("settle_timeout").value
        target = dict(zip(names, pts[-1].positions))
        while time.monotonic() < deadline:
            if all(n in self.current and abs(self.current[n] - v) < tol for n, v in target.items()):
                goal_handle.succeed()
                result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                return result
            self.send(names, pts[-1].positions)
            time.sleep(dt)

        self.get_logger().warn("Arm did not reach the final point within tolerance.")
        goal_handle.abort()
        result.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
        return result


def main():
    rclpy.init()
    node = PiperTrajectoryBridge()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()


if __name__ == "__main__":
    main()