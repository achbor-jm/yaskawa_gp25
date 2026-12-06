#!/usr/bin/env python3
"""Send the tool to X Y Z, pointing straight down, optionally rotated by YAW (degrees).

Usage:  ros2 run yaskawa_moveit send_target.py X Y Z [YAW_DEG] [--frame base_link]
"""
import sys
import math
import time
import argparse
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped


def main():
    parser = argparse.ArgumentParser(description="Send the tool to x y z (pointing down).")
    parser.add_argument("x", type=float, help="[m]")
    parser.add_argument("y", type=float, help="[m]")
    parser.add_argument("z", type=float, help="[m]")
    parser.add_argument("yaw", type=float, nargs="?", default=0.0,
                        help="gripper rotation about the vertical axis [deg], default 0")
    parser.add_argument("--frame", default="base_link", help="frame the numbers are in")
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = Node("send_target")
    pub = node.create_publisher(PoseStamped, "target_pose", 10)

    # Wait (max 5 s) until the commander is listening, so the message isn't lost
    start = time.time()
    while pub.get_subscription_count() == 0 and time.time() - start < 5.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        print("No commander is listening on /target_pose. Is the launch running?")
        node.destroy_node()
        rclpy.shutdown()
        return

    msg = PoseStamped()
    msg.header.frame_id = args.frame
    msg.pose.position.x = args.x
    msg.pose.position.y = args.y
    msg.pose.position.z = args.z
    half = math.radians(args.yaw) / 2.0          # tool Z down, rotated by yaw
    msg.pose.orientation.x = math.cos(half)
    msg.pose.orientation.y = math.sin(half)
    msg.pose.orientation.z = 0.0
    msg.pose.orientation.w = 0.0

    pub.publish(msg)
    rclpy.spin_once(node, timeout_sec=0.5)       # give the message time to go out
    print(f"Target sent: x={args.x:.3f} y={args.y:.3f} z={args.z:.3f} yaw={args.yaw:.1f}° "
          f"(frame {args.frame}, tool down)")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()