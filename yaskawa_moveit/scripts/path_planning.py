import rclpy
import numpy as np
import cv2

from geometry_msgs.msg import PoseArray, Pose


class PathPlanner():
    def region_at(self, u, v):
        """Smallest detected boundary containing pixel (u, v), or None."""
        with self.det_lock:                       # <- use the lock your detection_loop uses
            polys = [p.copy() for p in self.boundaries]   # <- full-res Nx2 pixel polygons
        hits = [p for p in polys
                if cv2.pointPolygonTest(p.reshape(-1, 1, 2).astype(np.int32),
                                        (float(u), float(v)), False) >= 0]
        return min(hits, key=lambda p: cv2.contourArea(p.reshape(-1, 1, 2).astype(np.int32))) if hits else None

    def make_coverage(self, poly_px):
        """Pixel polygon -> list of (x, y, z) raster waypoints in base_link."""
        s = self.get_parameter("path_spacing").value
        m = self.get_parameter("edge_margin").value
        z = self.get_parameter("plane_z").value + self.get_parameter("path_height").value
        lift = self.get_parameter("lift_height").value

        pts = []
        for u, v in poly_px.reshape(-1, 2):
            p = self.pixel_to_base(float(u), float(v))   # <- your helper; must return (x, y, ...) or None
            if p is None:
                return None
            pts.append([p[0], p[1]])
        pts = np.array(pts, dtype=np.float64)

        # rotate so the region's long side lies along local x
        (cx, cy), (w, h), ang = cv2.minAreaRect(pts.astype(np.float32))
        th = np.deg2rad(ang if w >= h else ang + 90.0)
        R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
        c = np.array([cx, cy])
        loc = (pts - c) @ R
        loc_cnt = loc.astype(np.float32).reshape(-1, 1, 2)

        # scanlines -> strokes (start, end) in local coords, alternating direction
        strokes = []
        n = len(loc)
        ys = np.arange(loc[:, 1].min() + m, loc[:, 1].max() - m + 1e-9, s)
        for k, y in enumerate(ys):
            xs = []
            for i in range(n):
                (x1, y1), (x2, y2) = loc[i], loc[(i + 1) % n]
                if (y1 <= y < y2) or (y2 <= y < y1):
                    xs.append(x1 + (y - y1) * (x2 - x1) / (y2 - y1))
            xs.sort()
            segs = [(xs[j] + m, xs[j + 1] - m) for j in range(0, len(xs) - 1, 2)
                    if xs[j + 1] - xs[j] > 2 * m]
            if k % 2:
                segs = [(b, a) for a, b in reversed(segs)]
            strokes += [((a, y), (b, y)) for a, b in segs]
        if not strokes:
            return None

        # join strokes; lift over when the connecting move would leave the region
        to_base = lambda q: (np.array(q) @ R.T + c)
        wps = []
        for i, (a, b) in enumerate(strokes):
            if i:
                prev = strokes[i - 1][1]
                mid = ((prev[0] + a[0]) / 2, (prev[1] + a[1]) / 2)
                if cv2.pointPolygonTest(loc_cnt, mid, False) < 0:
                    pb, ab = to_base(prev), to_base(a)
                    wps += [(pb[0], pb[1], z + lift), (ab[0], ab[1], z + lift)]
            for q in (a, b):
                qb = to_base(q)
                wps.append((qb[0], qb[1], z))
        return wps

    def send_coverage(self, poly_px):
        wps = self.make_coverage(poly_px)
        if not wps:
            self.get_logger().warn("Region too small for the current spacing/margin")
            return
        reach = self.get_parameter("max_reach").value
        if any(np.hypot(x, y) > reach for x, y, _ in wps):
            self.get_logger().warn("Part of this region is beyond max_reach, not sending")
            return
        yaw = np.deg2rad(self.get_parameter("tool_yaw_deg").value)
        msg = PoseArray()
        msg.header.frame_id = "base_link"
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y, z in wps:
            p = Pose()
            p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
            p.orientation.x, p.orientation.y = float(np.cos(yaw / 2)), float(np.sin(yaw / 2))
            p.orientation.z = p.orientation.w = 0.0          # tool pointing down, same as send_target
            msg.poses.append(p)
        self.path_pub.publish(msg)
        self.get_logger().info(f"Coverage path sent: {len(wps)} waypoints")