#!/usr/bin/env python3
import math
import cv2 
import rclpy
import yaml
import threading
import time
import json
import numpy as np




from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped, Point, PoseArray, Pose
from visualization_msgs.msg import Marker, MarkerArray
from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener

# from grinding_detection.src.detection import filter_kmeans_augmented
from grinding_detection.src.calibration_config import load_values
from updated_grinding_detection.load_calibration import process_image
from updated_grinding_detection.src import load_calibration

def rotate(q, v):
    """This ,ethod rotates a vetor v by quartenion q  = (x, y, z, w)."""
    x, y, z, w = q
    vx, vy, vz = v
    tx, ty, tz = 2 * (y * vz - z *vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx)
    )

class TargetSelector(Node):
    def __init__(self):
        super().__init__("target_selector")
        self.declare_parameter("image_topic",  "/overhead_camera/image_raw")
        self.declare_parameter("info_topic",  "/overhead_camera/camera_info")
        self.declare_parameter("base_frame",  "base_link")
        self.declare_parameter("plane_z",  0.75)
        self.declare_parameter("hover",  0.05)
        self.declare_parameter("max_reach",  1.6)
        self.declare_parameter("tool_yaw_deg", 0.0)  #tool rotation about vertical
        self.declare_parameter("detect_scale", 0.5)
        self.declare_parameter("min_region_area_px", 200.0)  # Threshold to determinie which region to consider
        self.declare_parameter("boundary_epsilon_px", 2.0) # Boundary simplification (0 == keep every point)


        # real camera parameters
        self.declare_parameter("camera_device", 2) #/dev/video2
        self.declare_parameter("camera_width", 1280)
        self.declare_parameter("camera_height", 720)
        self.declare_parameter("camera_info_file", "")
        self.declare_parameter("camera_frame", "camera_optical")

        # path plannig parameters
        self.declare_parameter("path_spacing", 0.02)
        self.declare_parameter("edge_margin", 0.01)
        self.declare_parameter("path_height", 0.03)
        self.declare_parameter("lift_height", 0.03)

        # adding pathway points publisher
        self.path_pub = self.create_publisher(PoseArray, "coverage_path", 10)
        # self.path_planner  = PathPlanner()

        self.base_frame = self.get_parameter("base_frame").value
        self.bridge = CvBridge()
        self.frame = None
        self.K = None
        self.D = None
        self.det_contours = []
        self.camera_frame = None
        self.click = None

        self.tf_buffer = Buffer()
        
        self.tf_listener = TransformListener(self.tf_buffer, self)


        self.use_sim_time = self.get_parameter("use_sim_time").value
        self.cap = None
        if self.use_sim_time:
            self.create_subscription(Image, self.get_parameter("image_topic").value, self.on_image, 10)
            self.create_subscription(CameraInfo, self.get_parameter("info_topic").value, self.on_info, 10)
            self.get_logger().info("Simulaitng the Gazebo Camera")
        else:
            self.open_real_camera()
        self.det_params = load_values()
        self.calibration = load_calibration("calibration0")
        print(f"calibration is==>>{self.calibration}")

        #detection rins in its own separate thread so the video stays smooth
        self.det_lock = threading.Lock()
        self.det_frame = None
        self.det_mask  = None
        self.det_hz = 0.0
        self.det_running = True
        self.det_thread =  threading.Thread(target=self.detection_loop, daemon=True)
        self.det_thread.start()

        self.pub = self.create_publisher(PoseStamped, "target_pose", 10)
        self.boundary_pub = self.create_publisher(MarkerArray, "detected_boundaries", 10)
        self.create_timer(0.5, self.publish_boundaries)
        self.get_logger().info("Click on the point to send the arm there. Press 'q' to cancel movement")

    def open_real_camera(self):
        dev = self.get_parameter("camera_device").value
        w = self.get_parameter("camera_width").value
        h = self.get_parameter("camera_height").value
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            raise RuntimeError(f"Could not open /dev/video{dev}")
        self.get_logger().info(
            f"Real camera: /dev/video{dev} at "
            f"{int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))}X{int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}"
        )
        # Lens intrinsics from the camera_calibration result (needed for clicking)
        self.camera_frame = self.get_parameter("camera_frame").value
        info_file = self.get_parameter("camera_info_file").value
        if info_file:
            with open(info_file) as f:
                calib = yaml.safe_load(f)
            self.K = calib["camera_matrix"]["data"]
            self.D = calib.get("distortion_coefficients", {}).get("data")
            self.get_logger().info(f"Loaded intrinsics from {info_file}")
        else:
            self.get_logger().warn("No camera_info_file given: detection works, clicking is disabled.")

    def grab_real_frame(self):
        ok, frame = self.cap.read()
        if ok:
            self.frame = frame


    def on_info(self, msg):
        self.K = msg.k
        self.camera_frame = msg.header.frame_id

    def on_image(self, msg):
        self.frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")


    def pixel_ray(self, u, v):
        """Viewing ray of a pixel in the camera's optical frame (lens distortion removed)"""
        if self.D is not None and any(abs(d) > 0  for d in self.D):
            K = np.array(self.K, dtype=float).reshape(3,3)
            pts = cv2.undistortPoints(np.array([[[u, v]]], dtype=float), K, np.array(self.D, dtype=float))
            xn, yn = pts[0, 0]
            return (float(xn), float(yn), 1.0)
        fx,fy, cx, cy = self.K[0], self.K[4], self.K[2], self.K[5]
        return ((u - cx)/ fx, (v - cy)/ fy, 1.0)


    def lookup_camera_tf(self):
        return self.tf_buffer.lookup_transform(self.base_frame, self.camera_frame, Time())

    def pixel_to_base(self, u, v, tf):
        """Where the pixel's ray hits the wowrking plane as (x,y ) n the base_frame or None"""
        t, r = tf.transform.translation, tf.transform.rotation
        d = rotate((r.x, r.y, r.z, r.w), self.pixel_ray(u, v))
        if abs(d[2]) < 1e-6:
            return None
        s = (self.get_parameter("plane_z").value - t.z) / d[2]
        if s <= 0:
            return None
        return (t.x + s *d[0], t.y + s * d[1])

    def on_mouse(self, event, u, v, flags, param):
        if event != cv2.EVENT_LBUTTONDOWN:
            return

        #Left click branch
        if event == cv2.EVENT_LBUTTONDOWN and not (flags & cv2.EVENT_FLAG_CTRLKEY):
            poly = self.region_at(u, v)
            if poly is not None:
                self.send_coverage(poly)
                return       
            
        self.get_logger().info(f"Click at pixel ({u}, {v})")

        if self.K is None:
            self.get_logger().warn("No camera_info received yet - check the info_topic name.")
            return

        try:
            tf = self.lookup_camera_tf()
        except Exception as e:
            self.get_logger().warn(f"Camera TF is not available yet: {e}")
            return
        p = self.pixel_to_base(u, v, tf)
        if p is None:
            self.get_logger().warn("That pixel does not hit the work plane.")
            return
        x, y = p
        plane_z = self.get_parameter("plane_z").value
        # fx, fy, cx, cy = self.K[0], self.K[4], self.K[2], self.K[5]
        # ray = ((u - cx) / fx, (v - cy) / fy, 1.0)     # ray in camera's  optical frame

        # try:
        #     tf = self.tf_buffer.lookup_transform(self.base_frame, self.camera_frame, Time())
        # except Exception as e:
        #     self.get_logger().warn(f"Camera TF is not available yet: {e}")
        #     return
        # t, r = tf.transform.translation, tf.transform.rotation
        # d = rotate((r.x, r.y, r.z, r.w), ray)
        # plane_z = self.get_parameter("plane_z").value

        # if abs(d[2]) < 1e-6:
        #     return
        # s = (plane_z - t.z) / d[2]
        # if s<=0:
        #     return
        # x, y = t.x + s * d[0], t.y + s * d[1]

        if math.hypot(x, y) > self.get_parameter("max_reach").value:
            self.get_logger().warn(f"The point ({x:.2f}, {y:.2f}) is outside safe reach zone. Choose another point")
            return

        pose = PoseStamped()
        pose.header.frame_id = self.base_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = plane_z + self.get_parameter("hover").value

        half = math.radians(self.get_parameter("tool_yaw_deg").value) /2.0
        pose.pose.orientation.x = math.cos(half)  # tool has to point directly downwards
        pose.pose.orientation.y = math.sin(half) # rotate the tool by yaw_deg about vertical axis
        pose.pose.orientation.z = 0.0   
        pose.pose.orientation.w = 0.0
        self.pub.publish(pose)
        self.click = (u,v)
        self.get_logger().info(f"Pixel ({u}, {v}) --->>> target x = {x:.3f} y = {y:.3f}, z = {pose.pose.position.z:.3f}")


    # def filter_live(self, image, **kwargs):
    #     params = load_values()

    #     return filter_kmeans_augmented(
    #         image=image,
    #         intensity=params["intensity"],
    #         K=params["K"],
    #         max_component=params["max_component"],
    #         threshold=params["threshold"],
    #         kernel_size=params["kernel_size"],
    #     )

    #detection methods
    def submit_for_detection(self, frame):
        """Hand the latest frame over for detecion"""
        with self.det_lock:
            self.det_frame = frame

    def detection_loop(self):
        scale = self.get_parameter("detect_scale").value

        while self.det_running:
            with self.det_lock:
                frame, self.det_frame = self.det_frame, None
            if frame is None:
                time.sleep(0.005)
                continue
            t0 = time.time()
            small = frame if scale == 1.0 else cv2.resize(
                frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA
            )
            try:
                # calibration = load_calibration("example_calibration")
                mask, _, _ = process_image(plate=small, calibration=self.calibration)
                mask = np.asarray(mask).astype(np.uint8)
                contours = self.extract_boundaries(mask, frame.shape)  # Use this line incase you want to use mask data to draw polygons
                # contours = [np.asarray(p, dtype=np.float32).reshape(-1, 2) / scale for p in polygons if len(p) >= 3]
                # print(result)
            except Exception as e:
                self.get_logger().warn(f"Detection failed: {e}")
                continue
            with self.det_lock:
                self.det_mask = mask
                self.det_contours = contours
            self.det_hz = 1.0 / max(time.time() - t0, 1e-6)

    def extract_boundaries(self, mask, frame_shape):
        """Closed outer boundaries of detected regions, in full-resolution pixel coordinates."""
        m = mask
        if m.ndim == 3:
            m = cv2.cvtColor(m, cv2.COLOR_BGR2GRAY)
        m = (m > 0).astype(np.uint8) * 255
        sx = frame_shape[1] / m.shape[1]          # mask -> full-res scale factors
        sy = frame_shape[0] / m.shape[0]
        min_area = self.get_parameter("min_region_area_px").value
        eps = self.get_parameter("boundary_epsilon_px").value / sx

        contours, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        out = []
        for c in contours:
            if cv2.contourArea(c) * sx * sy < min_area:
                continue
            if eps > 0:
                c = cv2.approxPolyDP(c, eps, True)
            pts = c.reshape(-1, 2).astype(np.float32)
            pts[:, 0] *= sx
            pts[:, 1] *= sy
            out.append(pts)
        return out

    def publish_boundaries(self):
        """Publish the boundaries as closed outlines in base_frame (RViz MarkerArray)."""
        with self.det_lock:
            contours = list(self.det_contours)
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        if contours and self.K is not None:
            try:
                tf = self.lookup_camera_tf()
            except Exception:
                return
            z = self.get_parameter("plane_z").value
            for i, c in enumerate(contours):
                pts = [self.pixel_to_base(float(u), float(v), tf) for u, v in c]
                pts = [p for p in pts if p is not None]
                if len(pts) < 3:
                    continue
                m = Marker()
                m.header.frame_id = self.base_frame
                m.header.stamp = self.get_clock().now().to_msg()
                m.ns, m.id = "detected_boundaries", i
                m.type, m.action = Marker.LINE_STRIP, Marker.ADD
                m.scale.x = 0.003
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.8, 0.0, 1.0
                m.pose.orientation.w = 1.0
                m.points = [Point(x=p[0], y=p[1], z=z) for p in pts + [pts[0]]]   # closed loop
                markers.markers.append(m)
        self.boundary_pub.publish(markers)

    def save_boundaries(self, path="/tmp/boundaries.json"):
        """Save every boundary in pixels and in base_frame coordinates."""
        with self.det_lock:
            contours = list(self.det_contours)
        try:
            tf = self.lookup_camera_tf() if self.K is not None else None
        except Exception:
            tf = None
        regions = []
        for i, c in enumerate(contours):
            base = None
            if tf is not None:
                base = [self.pixel_to_base(float(u), float(v), tf) for u, v in c]
                base = [[round(p[0], 4), round(p[1], 4)] for p in base if p is not None]
            regions.append({"id": i, "pixels": c.round(1).tolist(), "base_xy": base})
        data = {"base_frame": self.base_frame, "plane_z": self.get_parameter("plane_z").value,
                "regions": regions}
        with open(path, "w") as f:
            json.dump(data, f, indent=2)
        self.get_logger().info(f"Saved {len(regions)} boundaries to {path}")

    
    # This function is deprecated.
    # def filter_live(self, image):
    #     params = self.det_params

    #     return filter_kmeans_augmented(
    #         image=image,
    #         intensity=params["intensity"],
    #         K=params["K"],
    #         max_component=params["max_component"],
    #         threshold=params["threshold"],
    #         kernel_size=params["kernel_size"],
    #     )


    # Helper functions for path planning
    def region_at(self, u, v):
        """Smallest detected boundary containing pixel (u, v), or None."""
        with self.det_lock:                       # <- use the lock your detection_loop uses
            polys = [p.copy() for p in self.det_contours]   # <- full-res Nx2 pixel polygons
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

        # pts = []
        # for u, v in poly_px.reshape(-1, 2):
        #     p = self.pixel_to_base(float(u), float(v))   # <- your helper; must return (x, y, ...) or None
        if self.K is None:
            self.get_logger().warn("No camera intrinsics yet, cannot plan a path.")
            return None
        try:
            tf = self.lookup_camera_tf()
        except Exception as e:
            self.get_logger().warn(f"Camera TF is not available yet: {e}")
            return None

        pts = []
        for u, v in poly_px.reshape(-1, 2):
            p = self.pixel_to_base(float(u), float(v), tf)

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
        msg.header.frame_id = self.base_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y, z in wps:
            p = Pose()
            p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
            p.orientation.x, p.orientation.y = float(np.cos(yaw / 2)), float(np.sin(yaw / 2))
            p.orientation.z = p.orientation.w = 0.0          # tool pointing down, same as send_target
            msg.poses.append(p)
        self.path_pub.publish(msg)
        self.get_logger().info(f"Coverage path sent: {len(wps)} waypoints")

    
    

def overlay_mask(img, mask, color=(0,0,255), alpha=0.4):
        """Draw detected regions on img: semi-transparent fill + outline."""
        if mask is None:
            return img
        m = mask
        if m.ndim == 3:                                   # colour mask -> single channel
            m = cv2.cvtColor(m, cv2.COLOR_BGR2GRAY)
        if m.shape[:2] != img.shape[:2]:                  # match the frame size
            m = cv2.resize(m.astype("uint8"), (img.shape[1], img.shape[0]),
                        interpolation=cv2.INTER_NEAREST)
        m = (m > 0).astype("uint8") * 255                 # any non-zero = detected

        filled = img.copy()
        filled[m > 0] = color
        out = cv2.addWeighted(filled, alpha, img, 1 - alpha, 0)
        contours, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(out, contours, -1, color, 2)
        return out





def main():
    rclpy.init()
    node = TargetSelector()
    window = "Overhead camera - click camera to move"
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(window, node.on_mouse)
    show_overlay = True

    try:
        while rclpy.ok():
            # rclpy.spin_once(node, timeout_sec=0.01)
            # if node.frame is not None:
            #     img = node.frame.copy()

            #     # passing the image for detection
            #     _, mask  = node.filter_live(image=img)
            #     print(mask)
            rclpy.spin_once(node, timeout_sec=0.01)
            if not node.use_sim_time:
                node.grab_real_frame()
            if node.frame is not None:
                img = node.frame.copy()

                # detection runs in the background and we are using the latest result here
                node.submit_for_detection(node.frame)

                with node.det_lock:
                    mask = node.det_mask
                    contours  = list(node.det_contours)

                if show_overlay and mask is not None:
                    img = overlay_mask(img, mask)
                    for i, c in enumerate(contours):
                        pts = c.astype(np.int32).reshape(-1, 1, 2)
                        cv2.polylines(img, [pts], True, (0, 255, 255), 2)               # A yellow boundary
                        cx_, cy_ = int(pts[:, 0, 0].mean()), int(pts[:, 0, 1].mean())
                        cv2.putText(img, str(i), (cx_ ,cy_), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

                cv2.putText(img, f"detection {node.det_hz:.1f}Hz", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

                # _, mask = node.filter_live(image=img)
                # cv2.imshow("Detection mask", mask)
                # print(mask.shape)

                if node.click:
                    cv2.drawMarker(img, node.click, (0, 255, 0), cv2.MARKER_CROSS, 30, 2)
                cv2.imshow(window, img)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break

            if key == ord('m'):
                show_overlay = not show_overlay

            if key == ord("b"):
                node.save_boundaries("/tmp/boundaries.json")
                
            if key == ord('s') and node.frame is not None:
                cv2.imwrite("/tmp/gazebo_frame.png", node.frame)
                node.get_logger().info("Saved /tmp/gazebo_frame.png")

    finally:
        node.det_running = False
        node.det_thread.join(timeout=1.0)
        cv2.destroyAllWindows()
        if node.cap is not None:
            node.cap.release()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()




