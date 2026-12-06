#!/usr/bin/env python3
"""TCP control demo: straight lines along Z/X/Y, then re-orient the tool about a fixed TCP point."""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Pose
from builtin_interfaces.msg import Duration
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint
from tf2_ros import Buffer, TransformListener

SUCCESS = 1


def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def q_axis(axis, ang):
    ax = np.array(axis, dtype=float)
    ax /= np.linalg.norm(ax)
    s = math.sin(ang / 2.0)
    return (ax[0] * s, ax[1] * s, ax[2] * s, math.cos(ang / 2.0))

def q_point(direction, q_down):
    """Turnt he tool from pointing down (q_down) to pint along 'direction (base_frame)"""
    down = np.array([0.0, 0.0, -1.0])
    d = np.array(direction, dtype=float)
    d /= np.linalg.norm(d)
    axis = np.cross(down, d)
    ang = math.acos(max(-1.0, min(1.0, float(down @ d))))
    if np.linalg.norm(axis) < 1e-9:
        return q_down if ang < 1e-3 else qmul(q_axis((1, 0, 0), math.pi), q_down)
    return qmul(q_axis(axis, ang), q_down)

class TcpDemo(Node):
    def __init__(self):
        super().__init__("tcp_demo")
        p = self.declare_parameter
        self.group = p("group", "arm").value
        self.ee = p("ee_link", "tool_tcp").value
        self.frame = p("frame", "base_link").value
        self.arm_joints = p("arm_joints", [f"joint{i}" for i in range(1, 7)]).value
        self.c = (p("center_x", 0.25).value, p("center_y", 0.0).value, p("center_z", 0.20).value)
        self.line = p("line_dist", 0.05).value                     # m each way
        self.tilt = math.radians(p("tilt_deg", 20.0).value)
        self.twist = math.radians(p("twist_deg", 45.0).value)
        self.yaw = math.radians(p("tool_yaw_deg", 180.0).value)    # 180 = PiPER tool-down
        self.vel = p("velocity_scaling", 0.1).value
        self.ang_step = math.radians(p("angle_step_deg", 2.0).value)
        self.step_mode = p("step_mode", True).value

        self.ik = self.create_client(GetPositionIK, "compute_ik")
        self.cart = self.create_client(GetCartesianPath, "compute_cartesian_path")
        self.move = ActionClient(self, MoveGroup, "move_action")
        self.exe = ActionClient(self, ExecuteTrajectory, "execute_trajectory")
        self.use_current = self.declare_parameter("use_current_pose", True).value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.get_logger().info("Waiting for MoveIt ...")
        self.ik.wait_for_service()
        self.cart.wait_for_service()
        self.move.wait_for_server()
        self.exe.wait_for_server()

        # tool pointing straight down (same convention as send_target.py)
        self.q0 = (math.cos(self.yaw / 2), math.sin(self.yaw / 2), 0.0, 0.0)

    # ---------- helpers ----------
    def call(self, fut):
        rclpy.spin_until_future_complete(self, fut)
        return fut.result()

    def pose(self, xyz, q):
        m = Pose()
        m.position.x, m.position.y, m.position.z = map(float, xyz)
        m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = map(float, q)
        return m

    def dense(self, keys):
        """Keyframe angles -> evenly spaced angles (keeps the TCP fixed between waypoints)."""
        out = [keys[0]]
        for k0, k1 in zip(keys[:-1], keys[1:]):
            n = max(1, int(math.ceil(abs(k1 - k0) / self.ang_step)))
            out += list(np.linspace(k0, k1, n + 1)[1:])
        return out

    def retime(self, traj):
        """MoveIt times Cartesian paths at full speed; stretch it to velocity_scaling."""
        s = self.vel
        for pt in traj.joint_trajectory.points:
            t = (pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9) / s
            pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1.0) * 1e9))
            pt.velocities = [v * s for v in pt.velocities]
            pt.accelerations = [a * s * s for a in pt.accelerations]
        return traj

    def wait_user(self, label):
        if self.step_mode:
            input(f"\n[Enter] -> {label} ")
        self.get_logger().info(label)


    def current_tcp(self):
        """Current TCP position + orientation in self.frame."""
        for _ in range(50):
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                t = self.tf_buffer.lookup_transform(self.frame, self.ee, rclpy.time.Time())
                tr, r = t.transform.translation, t.transform.rotation
                return (tr.x, tr.y, tr.z), (r.x, r.y, r.z, r.w)
            except Exception:
                pass
        raise RuntimeError(f"No TF from {self.frame} to {self.ee}")

    # ---------- motions ----------
    def go_to(self, pose):
        """Free-space move: IK for the pose, then plan in joint space (Pilz PTP, OMPL fallback)."""
        req = GetPositionIK.Request()
        req.ik_request.group_name = self.group
        req.ik_request.robot_state.is_diff = True
        req.ik_request.ik_link_name = self.ee
        req.ik_request.pose_stamped.header.frame_id = self.frame
        req.ik_request.pose_stamped.pose = pose
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout = Duration(sec=1)
        res = self.call(self.ik.call_async(req))
        if res.error_code.val != SUCCESS:
            # self.get_logger().error("No IK solution for the start pose - change center_x/y/z")
            self.get_logger().error("No IK solution for that pose")
            return False

        c = Constraints()
        for n, q in zip(res.solution.joint_state.name, res.solution.joint_state.position):
            if n in self.arm_joints:
                c.joint_constraints.append(JointConstraint(
                    joint_name=n, position=q, tolerance_above=0.01, tolerance_below=0.01, weight=1.0))

        for pipeline, planner in (("pilz_industrial_motion_planner", "PTP"),
                                  ("ompl", "RRTConnectkConfigDefault")):
            goal = MoveGroup.Goal()
            r = goal.request
            r.group_name = self.group
            r.start_state.is_diff = True
            r.num_planning_attempts = 1
            r.allowed_planning_time = 5.0
            r.max_velocity_scaling_factor = self.vel
            r.max_acceleration_scaling_factor = self.vel
            r.pipeline_id, r.planner_id = pipeline, planner
            r.goal_constraints = [c]
            goal.planning_options.plan_only = False
            gh = self.call(self.move.send_goal_async(goal))
            if gh.accepted and self.call(gh.get_result_async()).result.error_code.val == SUCCESS:
                return True
            self.get_logger().warn(f"{pipeline} failed, trying next planner")
        return False

    def segment(self, label, waypoints):
        """Straight-line (Cartesian) motion through the waypoints."""
        self.wait_user(label)
        req = GetCartesianPath.Request()
        req.header.frame_id = self.frame
        req.start_state.is_diff = True
        req.group_name = self.group
        req.link_name = self.ee
        req.waypoints = waypoints
        req.max_step = 0.005
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        res = self.call(self.cart.call_async(req))
        if res.error_code.val != SUCCESS or res.fraction < 0.99:
            self.get_logger().warn(f"  skipped: only {res.fraction * 100:.0f}% feasible "
                                   "(reduce line_dist / tilt_deg or move the center)")
            return False
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = self.retime(res.solution)
        gh = self.call(self.exe.send_goal_async(goal))
        ok = gh.accepted and self.call(gh.get_result_async()).result.error_code.val == SUCCESS
        self.get_logger().info("  done" if ok else "  execution failed")
        return ok

    def run(self):
        c, q0, d = self.c, self.q0, self.line
        if self.use_current:
            c, q0 = self.current_tcp()
            self.get_logger().info(f"Using current TCP as center: "
                                   f"({c[0]:.3f}, {c[1]:.3f}, {c[2]:.3f})")
        else:
            self.wait_user(f"Move to start pose {c}, tool down")
            if not self.go_to(self.pose(c, q0)):
                return
        # c, q0, d = self.c, self.q0, self.line
        # self.wait_user(f"Move to start pose {c}, tool down")
        # if not self.go_to(self.pose(c, q0)):
        #     return

        # 1) straight lines, orientation fixed
        # 1) straight lines: Z with the tool down, X/Y with the tool pointing along that axis
        lines = (
            (2, "Z", q0, "down"),
            (0, "X", q_point((1, 0, 0), self.q0), "+X"),
            (1, "Y", q_point((0, 1, 0), self.q0), "+Y"),
        )
        for axis, name, q, facing in lines:
            if q is not q0:
                self.wait_user(f"Re-orient: tool pointing {facing}")
                if not self.go_to(self.pose(c, q)):
                    self.get_logger().warn(f"  cannot point the tool {facing} here, skipping {name} line")
                    continue
            wps = []
            for off in (d, -d, 0.0):
                p = list(c)
                p[axis] += off
                wps.append(self.pose(p, q))
            self.segment(f"Straight line along {name} (+/-{d * 100:.0f} cm), tool {facing}", wps)

        # back to tool-down for the TCP-fixed moves
        self.wait_user("Re-orient: tool pointing down")
        if not self.go_to(self.pose(c, q0)):
            self.get_logger().error("Cannot return to the tool-down pose, stopping")
            return
        # for axis, name in ((2, "Z"), (0, "X"), (1, "Y")):
        #     wps = []
        #     for off in (d, -d, 0.0):
        #         p = list(c)
        #         p[axis] += off
        #         wps.append(self.pose(p, q0))
        #     self.segment(f"Straight line along {name} (+/-{d * 100:.0f} cm)", wps)

        # 2) TCP fixed, orientation changes
        a, b = self.tilt, self.twist
        tilt = lambda axis, t: self.pose(c, qmul(q_axis(axis, t), q0))

        self.segment(f"Rock about X (+/-{math.degrees(a):.0f} deg), TCP fixed",
                     [tilt((1, 0, 0), t) for t in self.dense([0, a, -a, 0])])
        self.segment(f"Rock about Y (+/-{math.degrees(a):.0f} deg), TCP fixed",
                     [tilt((0, 1, 0), t) for t in self.dense([0, a, -a, 0])])
        self.segment(f"Twist about vertical (+/-{math.degrees(b):.0f} deg), TCP fixed",
                     [tilt((0, 0, 1), t) for t in self.dense([0, b, -b, 0])])

        cone = [tilt((1, 0, 0), t) for t in self.dense([0, a])]
        cone += [tilt((math.cos(ph), math.sin(ph), 0), a) for ph in self.dense([0, 2 * math.pi])[1:]]
        cone += [tilt((1, 0, 0), t) for t in self.dense([a, 0])[1:]]
        self.segment(f"Cone: tool circles around the fixed TCP at {math.degrees(a):.0f} deg", cone)

        self.get_logger().info("Demo finished.")


def main():
    rclpy.init()
    node = TcpDemo()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()