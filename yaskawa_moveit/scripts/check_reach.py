#!/usr/bin/env python3

"""Print the rach zone of the arm"""
import math 
import sys 
import rclpy
from rclpy.node import Node 
from moveit_msgs.srv import GetPositionIK
GROUP, LINK, FRAME = "arm", "tool_tcp", "base_link"

def main():
    z = float(sys.argv[1]) if len (sys.argv) > 1 else 0.10
    yaw = float(sys.argv[2]) if len(sys.argv) >  2 else 180.0
    rclpy.init()
    node = Node("check_arm_reach")
    cli = node.create_client(GetPositionIK, "compute_ik")

    if not cli.wait_for_service(timeout_sec=5.0):
        print("compute_ik not available - is the PiPER launch (move_group) running?")
        return

    half  = math.radians(yaw) / 2.0
    xs = [round(0.00 + 0.05 * j, 2) for j in range(10)] # checks from 0.0 to 0.50
    ys = [round(0.25 - 0.05 * j , 2) for j in range(11)] # checks from +0.25 to -0.25

    print(f"\nTool pointing down, z = {z} m, yaw = {yaw}deg  #  = reachable    . = not")
    print("  y \\ x " + " ".join(f"{x:5.2f}" for x in xs))

    for y in ys:
        row = []
        for x in xs:
            req = GetPositionIK.Request()
            req.ik_request.group_name = GROUP
            req.ik_request.ik_link_name = LINK
            req.ik_request.avoid_collisions  = True
            req.ik_request.timeout.nanosec = 200_000_000
            ps = req.ik_request.pose_stamped
            ps.header.frame_id = FRAME
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, z
            ps.pose.orientation.x = math.cos(half)
            ps.pose.orientation.y = math.sin(half)
            fut  = cli.call_async(req)

            rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)
            ok = fut.result() is not None and fut.result().error_code.val == 1
            row.append("  #  " if ok else "  ,  ")
        print(f"{y:+6.2f} " + " ".join(row))

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
