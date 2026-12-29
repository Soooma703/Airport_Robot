"""Isaac Sim (Windows) <-> ROS 2 (WSL2) link.

WSL2 with networkingMode=mirrored drops UDP sent from Windows into WSL, so DDS discovery
between Isaac Sim's ROS bridge and ROS 2 in WSL does not work without firewall changes.
TCP from WSL to Windows on 127.0.0.1 does work, so triorb_sim.py serves a JSON stream on
127.0.0.1:24100 and this node turns it into ordinary ROS 2 topics:

  pub /clock, /tf, /sim/<ns>/odom, /sim/<ns>/scan, /sim/<ns>/state, /sim/carts
  sub /sim/<ns>/cmd_vel (Twist), /sim/<ns>/lifter_cmd (String)
  pub /sim/markers (MarkerArray: cage carts, dolly) for RViz
"""

from __future__ import annotations

import json
import math
import socket
import threading
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

LIDAR_Z = 0.27
DECK_TOP_LOW = 0.142


def yq(yaw):
    return math.cos(yaw / 2), math.sin(yaw / 2)


class IsaacLink(Node):
    def __init__(self):
        super().__init__("isaac_link")
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 24100)
        self.declare_parameter("ns", "triorb01")
        self.ns = self.get_parameter("ns").value
        ns = self.ns
        self.pub_clock = self.create_publisher(Clock, "/clock", 10)
        self.pub_tf = self.create_publisher(TFMessage, "/tf", 50)
        self.pub_odom = self.create_publisher(Odometry, f"/sim/{ns}/odom", 10)
        self.pub_scan = self.create_publisher(LaserScan, f"/sim/{ns}/scan", 5)
        self.pub_state = self.create_publisher(String, f"/sim/{ns}/state", 10)
        self.pub_carts = self.create_publisher(String, "/sim/carts", 2)
        self.pub_markers = self.create_publisher(MarkerArray, "/sim/markers", 2)
        self.create_subscription(Twist, f"/sim/{ns}/cmd_vel", lambda m: self.send({"type": "cmd_vel", "vx": m.linear.x, "vy": m.linear.y, "wz": m.angular.z}), 10)
        self.create_subscription(String, f"/sim/{ns}/lifter_cmd", lambda m: self.send({"type": "lifter", "cmd": m.data}), 10)
        # staff actions (simulation only): {"id": 100, "loaded": false}
        self.create_subscription(String, "/sim/capture", lambda m: self.send({"type": "capture", "name": m.data}), 10)
        self.create_subscription(String, "/sim/cart_cargo", lambda m: self.send(dict(json.loads(m.data), type="cargo")), 10)
        self.sock = None
        self.lock = threading.Lock()
        self.last_dolly = None
        threading.Thread(target=self.rx_loop, daemon=True).start()

    # ------------------------------------------------------------------ socket
    def send(self, obj):
        with self.lock:
            if self.sock is None:
                return
            try:
                self.sock.sendall((json.dumps(obj) + "\n").encode())
            except OSError:
                pass

    def rx_loop(self):
        host, port = self.get_parameter("host").value, int(self.get_parameter("port").value)
        while rclpy.ok():
            try:
                s = socket.create_connection((host, port), timeout=3)
                s.settimeout(None)
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                with self.lock:
                    self.sock = s
                self.get_logger().info(f"connected to Isaac Sim at {host}:{port}")
                buf = b""
                while rclpy.ok():
                    chunk = s.recv(1 << 16)
                    if not chunk:
                        break
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        try:
                            self.on_msg(json.loads(line))
                        except Exception as e:  # noqa: BLE001
                            self.get_logger().warn(f"bad message: {e}")
            except OSError:
                pass
            with self.lock:
                self.sock = None
            self.get_logger().info(f"waiting for Isaac Sim on {host}:{port} (run scripts\\run_isaac_sim.bat on Windows) ...", throttle_duration_sec=10.0)
            time.sleep(1.0)

    # ------------------------------------------------------------------ messages
    @staticmethod
    def stamp(h, t):
        h.stamp.sec = int(t)
        h.stamp.nanosec = int((t - int(t)) * 1e9)

    def tf(self, t, parent, child, x, y, z, yaw):
        T = TransformStamped()
        self.stamp(T.header, t)
        T.header.frame_id, T.child_frame_id = parent, child
        T.transform.translation.x, T.transform.translation.y, T.transform.translation.z = float(x), float(y), float(z)
        T.transform.rotation.w, T.transform.rotation.z = yq(yaw)
        return T

    def on_msg(self, m):
        t, ns, kind = m.get("t", 0.0), self.ns, m.get("type")
        if kind == "odom":
            c = Clock()
            c.clock.sec, c.clock.nanosec = int(t), int((t - int(t)) * 1e9)
            self.pub_clock.publish(c)
            o = Odometry()
            self.stamp(o.header, t)
            o.header.frame_id, o.child_frame_id = "odom", f"{ns}/base_link"
            o.pose.pose.position.x, o.pose.pose.position.y = m["x"], m["y"]
            o.pose.pose.orientation.w, o.pose.pose.orientation.z = yq(m["th"])
            o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = m["v"]
            self.pub_odom.publish(o)
            x, y, th = m["x"], m["y"], m["th"]
            dx, dy, phi = m["dolly"]
            c_, s_ = math.cos(th), math.sin(th)
            rx, ry = dx - x, dy - y
            tfm = TFMessage()
            tfm.transforms = [
                self.tf(t, "odom", f"{ns}/base_link", x, y, 0.0, th),
                self.tf(t, f"{ns}/base_link", f"{ns}/dolly", c_ * rx + s_ * ry, -s_ * rx + c_ * ry, 0.0, phi - th),
                self.tf(t, f"{ns}/dolly", f"{ns}/deck", 0.0, 0.0, DECK_TOP_LOW + m["lift_h"], 0.0),
                self.tf(t, f"{ns}/base_link", f"{ns}/laser", -0.02, 0.0, LIDAR_Z, 0.0),
            ]
            self.pub_tf.publish(tfm)
        elif kind == "scan":
            r = m["ranges"]
            s = LaserScan()
            self.stamp(s.header, t)
            s.header.frame_id = f"{ns}/laser"
            s.angle_min = -math.pi
            s.angle_increment = 2 * math.pi / len(r)
            s.angle_max = math.pi - s.angle_increment
            s.scan_time, s.range_min, s.range_max = 0.1, 0.05, 10.0
            s.ranges = [float("inf") if v is None else float(v) for v in r]
            self.pub_scan.publish(s)
        elif kind == "state":
            self.pub_state.publish(String(data=json.dumps(m["data"])))
        elif kind == "carts":
            self.pub_carts.publish(String(data=json.dumps(m["data"])))
            self.publish_markers(t, m["data"])

    def publish_markers(self, t, carts):
        arr = MarkerArray()
        for k, (cid, (x, y, z, yaw, loaded)) in enumerate(carts.items()):
            mk = Marker()
            self.stamp(mk.header, t)
            mk.header.frame_id = "odom"
            mk.ns, mk.id, mk.type, mk.action = "carts", k, Marker.CUBE, Marker.ADD
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = x, y, z + 0.85
            mk.pose.orientation.w, mk.pose.orientation.z = yq(yaw)
            mk.scale.x, mk.scale.y, mk.scale.z = 1.00, 0.80, 1.70
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = (0.8, 0.55, 0.3, 0.6) if loaded else (0.5, 0.5, 0.5, 0.4)
            arr.markers.append(mk)
        self.pub_markers.publish(arr)


def main():
    rclpy.init()
    node = IsaacLink()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
