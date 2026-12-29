"""TriOrb BASE + towed lift dolly (official A-method model Ver.3) in an airport cargo warehouse.

The dolly has no drive motor: it is a dynamic body on four swivel casters, joined to the TriOrb by one pin
that is free to turn (towed_dolly.py).  Only the TriOrb and the lift take commands.

Run with Isaac Sim's Python (Windows):
    C:\\isaacsim\\python.bat triorb_sim.py              # GUI + ROS 2 bridge
    C:\\isaacsim\\python.bat triorb_sim.py --selftest   # whole route without ROS, headless

Simulation-side ROS 2 interface (standard messages only, so the bundled ROS libs suffice).
The TriOrb API itself (/triorb01/drive/..., custom TriOrb types) is provided by the
`triorb_sim_bridge` package running in WSL2, which talks to these topics:

  sub  /sim/triorb01/cmd_vel      geometry_msgs/Twist   robot-frame velocity (x fwd, y left, z CCW)
  sub  /sim/triorb01/lifter_cmd   std_msgs/String       "up" | "down"
  pub  /sim/triorb01/odom         nav_msgs/Odometry     odom -> triorb01/base_link (ground truth)
  pub  /sim/triorb01/scan         sensor_msgs/LaserScan safety-scanner emulation (PhysX raycasts)
  pub  /sim/triorb01/state        std_msgs/String       JSON: lift / hitch angle / dolly pose / attached cart
  pub  /sim/carts                 std_msgs/String       JSON: every cage cart pose (for the demo planner)
  pub  /tf, /clock
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true")
parser.add_argument("--selftest", action="store_true", help="drive the whole route (routes.py) without ROS; prints a report")
parser.add_argument("--no-ros", action="store_true", help="no ROS link at all")
parser.add_argument("--link", choices=["tcp", "dds"], default="tcp",
                    help="tcp: JSON link to the isaac_link node in WSL2 (default, works with mirrored networking); "
                         "dds: native rclpy publishers inside Isaac Sim")
parser.add_argument("--port", type=int, default=24100)
parser.add_argument("--roof", action="store_true", help="show the roof panels")
parser.add_argument("--save-usd", default=os.path.join(HERE, "..", "usd", "airport_cargo_warehouse.usd"))
parser.add_argument("--ns", default="triorb01")
parser.add_argument("--capture", default="", help="with --selftest: run with the GUI renderer and save PNG screenshots to this folder")
parser.add_argument("--max-time", type=float, default=0.0, help="quit after this many simulated seconds (0 = run until closed)")
args, _ = parser.parse_known_args()
if args.selftest:
    args.no_ros = True

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": args.headless or (args.selftest and not args.capture), "width": 1600, "height": 900})

import numpy as np  # noqa: E402
import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402
import isaacsim.core.experimental.utils.stage as stage_utils  # noqa: E402
from isaacsim.core.experimental.prims import RigidPrim  # noqa: E402
from isaacsim.core.simulation_manager import SimulationManager  # noqa: E402
from pxr import Gf, UsdGeom  # noqa: E402

if not args.no_ros and args.link == "dds":
    app_utils.enable_extension("isaacsim.ros2.bridge")
    simulation_app.update()

import layout as L  # noqa: E402
import models as M  # noqa: E402
import official_model as O  # noqa: E402
import scene_builder  # noqa: E402
import towed_dolly as D  # noqa: E402

PHYSICS_DT = 1.0 / 120.0


def yaw_quat(yaw):
    return [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]


def quat_yaw(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ----------------------------------------------------------------------------
# Simulation
# ----------------------------------------------------------------------------
class Sim:
    def __init__(self):
        stage_utils.create_new_stage()
        stage = stage_utils.get_current_stage()
        self.stage = stage
        t0 = time.time()
        self.carts, self.robot_paths = scene_builder.build_all(stage, show_roof=args.roof)
        print(f"[triorb_sim] stage built in {time.time() - t0:.1f}s, carts={len(self.carts)}")
        if args.save_usd:
            os.makedirs(os.path.dirname(os.path.abspath(args.save_usd)), exist_ok=True)
            stage.GetRootLayer().Export(os.path.abspath(args.save_usd))
            print(f"[triorb_sim] saved {os.path.abspath(args.save_usd)}")
        simulation_app.update()
        SimulationManager.setup_simulation(dt=PHYSICS_DT, device="cpu")
        self.train = D.TowedTrain(L.TRIORB_HOME)
        self.cart_view = RigidPrim([c["path"] for c in self.carts])
        self.cart_pose = np.array([[c["pose"][0], c["pose"][1], 0.0, c["pose"][2]] for c in self.carts])
        self.sim_t = 0.0
        self.scan_ranges = None
        self.excluded_prefixes = [self.robot_paths["root"]]
        self._set_camera()

    def _set_camera(self):
        if args.headless or (args.selftest and not args.capture):
            return
        try:
            from isaacsim.core.experimental.utils.viewport import set_camera_view  # type: ignore
        except Exception:
            try:
                from isaacsim.core.utils.viewports import set_camera_view  # type: ignore
            except Exception:
                return
        try:
            set_camera_view(eye=[-2.0, 24.0, 9.0], target=[5.0, 37.0, 0.5])
        except Exception as e:  # pragma: no cover
            print("[triorb_sim] camera:", e)

    # -- per physics step -----------------------------------------------------------
    def start_physics(self):
        """after play: bind the physics views and hook into every physics step"""
        from isaacsim.core.simulation_manager import IsaacEvents

        self.train.bind(self.stage, self.robot_paths)
        SimulationManager.register_callback(self.on_physics_step, event=IsaacEvents.PRE_PHYSICS_STEP)

    def on_physics_step(self, dt, context):
        tr = self.train
        self.phys_t = getattr(self, "phys_t", SimulationManager.get_simulation_time()) + dt
        tr.read()
        tr.pre_step(dt, self.phys_t)
        # a lifted cage is locked to the support rails: it follows the dolly (its mass is on the dolly)
        if tr.attached is not None:
            i, (rx, ry, rz, ryaw) = tr.attached
            kx, ky, kz, kphi = tr.deck_pose()
            c, s = math.cos(kphi), math.sin(kphi)
            self.cart_view.set_world_poses(positions=[[kx + c * rx - s * ry, ky + s * rx + c * ry, kz + rz]],
                                           orientations=[yaw_quat(kphi + ryaw)], indices=[i])
            self.cart_view.set_velocities(linear_velocities=[[0.0, 0.0, 0.0]], angular_velocities=[[0.0, 0.0, 0.0]], indices=[i])

    def update_visuals(self):
        if abs(self.train.lift_h - getattr(self, "_shown_h", -1.0)) > 2e-4:
            self._shown_h = self.train.lift_h
            D.pose_lift(self.robot_paths["lift_ops"], self._shown_h)

    def set_cargo(self, cart_id, loaded: bool):
        """Staff loading / unloading a cage cart: swap the visual between loaded and empty."""
        for i, c in enumerate(self.carts):
            if str(c["id"]) == str(cart_id):
                prim = stage_utils.get_current_stage().GetPrimAtPath(c["path"] + "/Visual")
                prim.SetInstanceable(False)          # an instance keeps showing the old parcels
                refs = prim.GetReferences()
                refs.ClearReferences()
                refs.AddInternalReference("/World/Prototypes/Cart" + (("Loaded1" if i % 2 else "Loaded2") if loaded else "Empty"))
                c["loaded"] = bool(loaded)
                print(f"[triorb_sim] cart {cart_id} is now {'loaded' if loaded else 'empty'}", flush=True)
                return True
        return False

    def read_carts(self):
        pos, ori = self.cart_view.get_world_poses()
        pos = pos.numpy() if hasattr(pos, "numpy") else np.asarray(pos)
        ori = ori.numpy() if hasattr(ori, "numpy") else np.asarray(ori)
        self.cart_pose[:, :3] = pos
        self.cart_pose[:, 3] = [quat_yaw(q) for q in ori]

    def update_attachment(self):
        """Deck/cart contact handled geometrically (robust): once the rising deck top reaches
        the underside of a cart floor that is centred over the dolly, the cart rides on the
        deck; when the deck drops below the cart floor again the cart is released and stands
        on its own casters (dynamic rigid body)."""
        tr = self.train
        kx, ky, kz, kphi = tr.deck_pose()
        if tr.attached is None and tr.lift_target > 0 and kz >= L.CART_BASE_Z - 0.001:
            d = np.hypot(self.cart_pose[:, 0] - kx, self.cart_pose[:, 1] - ky)
            i = int(np.argmin(d))
            dyaw = abs(wrap(2 * (self.cart_pose[i, 3] - kphi))) / 2      # insertion from either end
            c, s = math.cos(kphi), math.sin(kphi)
            ex, ey = self.cart_pose[i, 0] - kx, self.cart_pose[i, 1] - ky
            lon, lat = c * ex + s * ey, -s * ex + c * ey
            if abs(lat) < 0.045 and abs(lon) < 0.03 and dyaw < math.radians(6) and abs(self.cart_pose[i, 2]) < 0.05:
                rel = (lon, lat, -L.CART_BASE_Z, wrap(self.cart_pose[i, 3] - kphi))
                tr.attached = (i, rel)
                tr._set_load(D.PARAM["cage_mass"] + (D.PARAM["cargo_mass"] if self.carts[i]["loaded"] else 0.0))
                self.excluded_prefixes = [self.robot_paths["root"], self.carts[i]["path"]]
                tr.events.append(f"t={self.sim_t:.1f}s deck contacts cart {self.carts[i]['id']} (offset lon={lon*1000:.0f}mm lat={lat*1000:.0f}mm yaw={math.degrees(dyaw):.1f}deg)")
            elif d[i] < 0.8 and not getattr(self, "_warned", False):
                self._warned = True
                tr.events.append(f"t={self.sim_t:.1f}s lift refused: cart {self.carts[i]['id']} misaligned (lon={lon:.3f} lat={lat:.3f} yaw={math.degrees(dyaw):.1f})")
        elif tr.attached is not None and kz < L.CART_BASE_Z - 0.001:
            i = tr.attached[0]
            tr.attached = None
            tr._set_load(0.0)
            self._warned = False
            self.excluded_prefixes = [self.robot_paths["root"]]
            tr.events.append(f"t={self.sim_t:.1f}s cart {self.carts[i]['id']} back on its casters")

    # -- safety scanner (PhysX raycasts, 270 deg ... here 360 deg / 1 deg) ------------
    def scan(self, n=360, rmax=10.0, z=M.LIDAR_Z):
        from omni.physx import get_physx_scene_query_interface

        sq = get_physx_scene_query_interface()
        tr = self.train
        ox = tr.x - 0.02 * math.cos(tr.th)
        oy = tr.y - 0.02 * math.sin(tr.th)
        ranges = np.full(n, np.inf, dtype=np.float32)
        excl = tuple(self.excluded_prefixes)
        for k in range(n):
            a = tr.th - math.pi + 2 * math.pi * k / n
            d = (math.cos(a), math.sin(a), 0.0)
            best = [rmax]

            def cb(hit, best=best):
                p = str(hit.rigid_body) if hit.rigid_body else str(hit.collision)
                if not p.startswith(excl) and hit.distance < best[0]:
                    best[0] = hit.distance
                return True

            sq.raycast_all((ox, oy, z), d, rmax, cb)
            if best[0] < rmax:
                ranges[k] = best[0]
        self.scan_ranges = ranges
        return ranges


# ----------------------------------------------------------------------------
# ROS 2 node (inside Isaac Sim, bundled rclpy)
# ----------------------------------------------------------------------------
class RosIO:
    def __init__(self, sim: Sim, ns: str):
        import rclpy
        from geometry_msgs.msg import TransformStamped, Twist
        from nav_msgs.msg import Odometry
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import String
        from tf2_msgs.msg import TFMessage

        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node("isaac_triorb_sim")
        self.sim, self.ns = sim, ns
        self.M = dict(TransformStamped=TransformStamped, Odometry=Odometry, Clock=Clock, LaserScan=LaserScan, String=String, TFMessage=TFMessage)
        n = self.node
        n.create_subscription(Twist, f"/sim/{ns}/cmd_vel", self._on_twist, 10)
        n.create_subscription(String, f"/sim/{ns}/lifter_cmd", lambda m: sim.train.lifter(m.data.strip().lower()), 10)
        self.pub_clock = n.create_publisher(Clock, "/clock", 10)
        self.pub_tf = n.create_publisher(TFMessage, "/tf", 50)
        self.pub_odom = n.create_publisher(Odometry, f"/sim/{ns}/odom", 10)
        self.pub_scan = n.create_publisher(LaserScan, f"/sim/{ns}/scan", 5)
        self.pub_state = n.create_publisher(String, f"/sim/{ns}/state", 10)
        self.pub_carts = n.create_publisher(String, "/sim/carts", 2)
        self.last = {"odom": -1, "scan": -1, "state": -1, "carts": -1}

    def _on_twist(self, m):
        self.sim.train.set_cmd(m.linear.x, m.linear.y, m.angular.z, self.sim.sim_t)

    def _stamp(self, msg_header):
        t = self.sim.sim_t
        msg_header.stamp.sec = int(t)
        msg_header.stamp.nanosec = int((t - int(t)) * 1e9)

    def _tf(self, parent, child, x, y, z, yaw):
        T = self.M["TransformStamped"]()
        self._stamp(T.header)
        T.header.frame_id, T.child_frame_id = parent, child
        T.transform.translation.x, T.transform.translation.y, T.transform.translation.z = float(x), float(y), float(z)
        q = yaw_quat(yaw)
        T.transform.rotation.w, T.transform.rotation.z = q[0], q[3]
        return T

    def spin(self):
        self.rclpy.spin_once(self.node, timeout_sec=0.0)

    def publish(self):
        sim, tr, ns, t = self.sim, self.sim.train, self.ns, self.sim.sim_t
        c = self.M["Clock"]()
        c.clock.sec, c.clock.nanosec = int(t), int((t - int(t)) * 1e9)
        self.pub_clock.publish(c)
        if t - self.last["odom"] >= 1 / 30:
            self.last["odom"] = t
            o = self.M["Odometry"]()
            self._stamp(o.header)
            o.header.frame_id, o.child_frame_id = "odom", f"{ns}/base_link"
            o.pose.pose.position.x, o.pose.pose.position.y = tr.x, tr.y
            q = yaw_quat(tr.th)
            o.pose.pose.orientation.w, o.pose.pose.orientation.z = q[0], q[3]
            o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = map(float, tr.v)
            self.pub_odom.publish(o)
            dx, dy, phi = tr.dolly_pose()
            c_, s_ = math.cos(tr.th), math.sin(tr.th)
            rx, ry = dx - tr.x, dy - tr.y
            tfm = self.M["TFMessage"]()
            tfm.transforms = [
                self._tf("odom", f"{ns}/base_link", tr.x, tr.y, 0.0, tr.th),
                self._tf(f"{ns}/base_link", f"{ns}/dolly", c_ * rx + s_ * ry, -s_ * rx + c_ * ry, 0.0, wrap(phi - tr.th)),
                self._tf(f"{ns}/dolly", f"{ns}/deck", 0.0, 0.0, O.RAIL_TOP_LOW + tr.lift_h, 0.0),
                self._tf(f"{ns}/base_link", f"{ns}/laser", -0.02, 0.0, M.LIDAR_Z, 0.0),
            ]
            self.pub_tf.publish(tfm)
        if t - self.last["scan"] >= 0.1:
            self.last["scan"] = t
            r = sim.scan()
            s = self.M["LaserScan"]()
            self._stamp(s.header)
            s.header.frame_id = f"{ns}/laser"
            s.angle_min, s.angle_max = -math.pi, math.pi - 2 * math.pi / len(r)
            s.angle_increment = 2 * math.pi / len(r)
            s.scan_time, s.range_min, s.range_max = 0.1, 0.05, 10.0
            s.ranges = [float(v) for v in r]
            self.pub_scan.publish(s)
        if t - self.last["state"] >= 0.1:
            self.last["state"] = t
            st = {
                "t": round(t, 2),
                "lift_h": round(tr.lift_h, 4), "lift_state": tr.lift_state,
                "hitch_angle_deg": round(math.degrees(tr.hitch_angle), 2),
                "attached_cart": None if tr.attached is None else sim.carts[tr.attached[0]]["id"],
                "dolly": [round(v, 3) for v in tr.dolly_pose()],
            }
            m = self.M["String"]()
            m.data = json.dumps(st)
            self.pub_state.publish(m)
        if t - self.last["carts"] >= 0.5:
            self.last["carts"] = t
            m = self.M["String"]()
            m.data = json.dumps({str(c["id"]): [round(float(v), 3) for v in sim.cart_pose[i]] + [c["loaded"]] for i, c in enumerate(sim.carts)})
            self.pub_carts.publish(m)


# ----------------------------------------------------------------------------
# TCP/JSON link to WSL2 (the isaac_link node republishes everything as ROS 2 topics)
# ----------------------------------------------------------------------------
class SimLink:
    """WSL2 in mirrored networking mode cannot receive UDP from Windows, so DDS discovery
    between Isaac Sim and ROS 2 in WSL fails without changing the firewall.  WSL *can* open
    TCP connections to Windows on 127.0.0.1, so Isaac Sim serves a newline-delimited JSON
    stream on 127.0.0.1:<port>; `ros2 run triorb_sim_bridge isaac_link` turns it into the
    /clock, /tf, /sim/<ns>/... topics and sends commands back on the same connection."""

    def __init__(self, sim: "Sim", ns: str, port: int):
        import socket

        self.sim, self.ns = sim, ns
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self.srv.bind(("127.0.0.1", port))
        except OSError as e:
            raise SystemExit(f"[triorb_sim] cannot open TCP port {port} on 127.0.0.1 ({e}). Another program or a Windows "
                             f"port reservation is using it. Start again with another port, e.g. --port 24200, and give "
                             f"the same number to WSL: ./scripts/run_ros_wsl.sh isaac_port:=24200")
        self.srv.listen(1)
        self.srv.setblocking(False)
        self.conn = None
        self.rx = b""
        self.tx = b""
        self.last = {"odom": -1, "scan": -1, "state": -1, "carts": -1}
        self.pending_capture = None
        print(f"[triorb_sim] waiting for the WSL2 isaac_link node on 127.0.0.1:{port}", flush=True)

    def spin(self):
        import socket

        if self.conn is None:
            try:
                self.conn, addr = self.srv.accept()
                self.conn.setblocking(False)
                self.conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                print(f"[triorb_sim] ROS link connected from {addr}", flush=True)
                self.tx = b""
                self.last = {k: -1 for k in self.last}
            except BlockingIOError:
                return
        try:
            while True:
                chunk = self.conn.recv(65536)
                if not chunk:
                    raise ConnectionResetError
                self.rx += chunk
        except BlockingIOError:
            pass
        except (ConnectionResetError, OSError):
            print("[triorb_sim] ROS link disconnected", flush=True)
            self.conn, self.rx, self.tx = None, b"", b""
            self.sim.train.set_cmd(0, 0, 0, self.sim.sim_t)
            return
        while b"\n" in self.rx:
            line, self.rx = self.rx.split(b"\n", 1)
            try:
                m = json.loads(line)
            except ValueError:
                continue
            tr = self.sim.train
            if m.get("type") == "cmd_vel":
                tr.set_cmd(float(m["vx"]), float(m["vy"]), float(m["wz"]), self.sim.sim_t)
            elif m.get("type") == "lifter":
                tr.lifter(str(m["cmd"]).lower())
            elif m.get("type") == "capture":
                self.pending_capture = str(m.get("name", "shot"))
            elif m.get("type") == "cargo":
                self.sim.set_cargo(m.get("id"), bool(m.get("loaded")))

    def _send(self, obj):
        """Queue one JSON line; the socket is non-blocking, so partial writes are kept in a
        buffer instead of being dropped mid-line (which would corrupt the stream)."""
        if self.conn is None:
            return
        if len(self.tx) > 4_000_000:      # reader stalled: drop whole messages, never half ones
            return
        self.tx += (json.dumps(obj, separators=(",", ":")) + "\n").encode()
        self._flush()

    def _flush(self):
        try:
            while self.tx:
                n = self.conn.send(self.tx)
                if n <= 0:
                    break
                self.tx = self.tx[n:]
        except BlockingIOError:
            pass
        except OSError:
            self.tx = b""

    def publish(self):
        if self.conn is None:
            return
        sim, tr, t = self.sim, self.sim.train, self.sim.sim_t
        if t - self.last["odom"] >= 1 / 30:
            self.last["odom"] = t
            dx, dy, phi = tr.dolly_pose()
            self._send({"type": "odom", "t": t, "x": tr.x, "y": tr.y, "th": tr.th, "v": [float(v) for v in tr.v],
                        "dolly": [dx, dy, phi], "lift_h": tr.lift_h})
        if t - self.last["scan"] >= 0.1:
            self.last["scan"] = t
            r = sim.scan()
            self._send({"type": "scan", "t": t, "ranges": [round(float(v), 3) if np.isfinite(v) else None for v in r]})
        if t - self.last["state"] >= 0.1:
            self.last["state"] = t
            self._send({"type": "state", "t": t, "data": {
                "t": round(t, 2), "lift_h": round(tr.lift_h, 4), "lift_state": tr.lift_state,
                "hitch_angle_deg": round(math.degrees(tr.hitch_angle), 2),
                "attached_cart": None if tr.attached is None else sim.carts[tr.attached[0]]["id"],
                "dolly": [round(v, 3) for v in tr.dolly_pose()]}})
        if t - self.last["carts"] >= 0.5:
            self.last["carts"] = t
            self._send({"type": "carts", "t": t, "data": {str(c["id"]): [round(float(v), 3) for v in sim.cart_pose[i]] + [c["loaded"]]
                                                           for i, c in enumerate(sim.carts)}})


# ----------------------------------------------------------------------------
# Self-test: the whole route of routes.py inside this process (no ROS)
# ----------------------------------------------------------------------------
class LocalMission:
    """Same steps and same follower as a_method_mission; pose and hitch angle are read at 10 Hz, 0.1 s late."""

    def __init__(self, sim):
        sys.path.insert(0, os.path.join(HERE, "..", "ros2_ws", "src", "triorb_sim_bridge", "triorb_sim_bridge"))
        import routes

        self.R, self.sim, self.i, self.leg, self.t_leg, self.wait = routes, sim, 0, None, 0.0, 0.0
        self.last, self.buf, self.loaded = -1.0, [], False
        self.report, self.min_scan = [], 9.9

    def cart_at(self, spot):
        x, y, _ = self.R.SPOTS[spot]
        return int(np.argmin(np.hypot(self.sim.cart_pose[:, 0] - x, self.sim.cart_pose[:, 1] - y)))

    def update(self, t):
        """returns True when the route is finished"""
        if t - self.last < 0.1 - 1e-6:
            return False
        self.last = t
        R, tr = self.R, self.sim.train
        if self.wait > 0:
            self.wait -= 0.1
            return False
        if self.i >= len(R.STEPS):
            return True
        st = R.STEPS[self.i]
        kind = st[0]
        if kind == "say":
            self.report.append(st[1])
        elif kind in ("tow", "dock", "place"):
            if self.leg is None:
                target = None
                if kind == "dock":
                    c = self.sim.cart_pose[self.cart_at(st[1])]
                    ref = math.radians(R.SPOTS[st[1]][2])
                    target = (float(c[0]), float(c[1]), ref + wrap(2 * (float(c[3]) - ref)) / 2)
                nominal = (*tr.dolly_pose()[:2], math.radians(round(math.degrees(tr.phi) / 90) * 90))
                self.leg, self.t_leg, self.buf = R.make_leg(st, nominal, self.loaded, target), t, []
                tr.max_hitch = 0.0
            self.buf = (self.buf + [((tr.x, tr.y, tr.th), tr.hitch_angle)])[-2:]
            tr.set_cmd(*self.leg.step(*self.buf[0], 0.1), self.sim.phys_t)
            if not self.leg.done:
                return False
            tr.set_cmd(0, 0, 0, self.sim.phys_t)
            d = tr.dolly_pose()
            self.report.append(f"  step {self.i:2d} {kind:5s} {t - self.t_leg:5.1f} s  hitch max {math.degrees(tr.max_hitch):4.1f} deg  path err {1000 * self.leg.max_e:4.0f} mm"
                               f"  dolly ({d[0]:.3f}, {d[1]:.3f}, {math.degrees(d[2]):.2f})" + (f"  gates {self.leg.gates}" if hasattr(self.leg, "gates") else ""))
            print("[selftest]", self.report[-1], flush=True)
            failed, self.leg, self.wait = getattr(self.leg, "failed", False), None, 0.6
            if failed:
                self.report.append("  !! could not line up")
                return True
        elif kind in ("lift", "lower"):
            want = "up" if kind == "lift" else "down"
            tr.lifter(want)
            if tr.lift_state != want:
                return False
            self.loaded = kind == "lift"
            if kind == "lift" and tr.attached is None:
                self.report.append(f"  !! no cart lifted; {tr.events[-1:]}")
                return True
            if kind == "lower":
                x, y, _ = R.SPOTS[st[1]]
                c = self.sim.cart_pose[self.cart_at(st[1])]
                self.report.append(f"  cart lowered at {st[1]}: error {1000 * math.hypot(c[0] - x, c[1] - y):.0f} mm, yaw {math.degrees(c[3]):.1f}")
                print("[selftest]", self.report[-1], flush=True)
            self.wait = 0.5
        elif kind == "cargo":
            self.sim.set_cargo(self.sim.carts[self.cart_at(st[1])]["id"], bool(st[2]))
        self.i += 1
        return False


def capture(name, eye, target, settle=60, sim=None):
    """Point the viewport camera and save a PNG (GUI renderer only)."""
    if not args.capture:
        return
    try:
        from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file  # type: ignore
        # a dedicated camera prim, so a viewport the user is orbiting does not move the shot
        stage = stage_utils.get_current_stage()
        cam_path = "/World/Cameras/Shot"
        cam = UsdGeom.Camera.Get(stage, cam_path)
        if not cam:
            cam = UsdGeom.Camera.Define(stage, cam_path)
            cam.CreateFocalLengthAttr(18.0)
            cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 500))
        m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse()
        xf = UsdGeom.Xformable(cam)
        xf.ClearXformOpOrder()
        xf.AddTransformOp().Set(m)
        vp = get_active_viewport()
        prev_cam = vp.camera_path
        vp.camera_path = cam_path
        for _ in range(settle):
            simulation_app.update()
        os.makedirs(args.capture, exist_ok=True)
        path = os.path.abspath(os.path.join(args.capture, name + ".png"))
        if os.path.exists(path):
            os.remove(path)
        capture_viewport_to_file(get_active_viewport(), path)
        for _ in range(300):  # the capture is written asynchronously: wait for the file
            simulation_app.update()
            if os.path.exists(path) and os.path.getsize(path) > 0:
                break
        for _ in range(5):
            simulation_app.update()
        vp.camera_path = prev_cam
        print("[triorb_sim] captured", path)
    except Exception as e:  # pragma: no cover
        print("[triorb_sim] capture failed:", e)


# camera (eye, target) for the screenshot taken after each drop-off, chosen clear of walls/equipment
SHOT_CAMS = {
    "infeed": ((7.5, 40.5, 3.0), (4.6, 43.3, 0.6)),
    "unload_1": ((4.0, 38.5, 3.0), (7.0, 35.0, 0.6)),
    "storage": ((19.6, 45.3, 3.2), (18.1, 41.0, 0.5)),
    "uld": ((31.8, 17.6, 3.0), (35.2, 14.0, 0.6)),
    "unload_2": ((8.5, 38.5, 3.0), (5.2, 35.0, 0.6)),
}


def run():
    sim = Sim()
    ros = None if args.no_ros else (RosIO(sim, args.ns) if args.link == "dds" else SimLink(sim, args.ns, args.port))
    app_utils.play()
    simulation_app.update()
    sim.start_physics()
    local = LocalMission(sim) if args.selftest else None
    carts0 = None
    frames = 0
    wall0, sim0 = time.time(), None
    while simulation_app.is_running():
        if not app_utils.is_playing():
            simulation_app.update()
            if ros:
                ros.spin()
            continue
        t = SimulationManager.get_simulation_time()
        sim.sim_t = t
        if ros:
            # keep simulated time in step with the wall clock so the ROS side sees real time
            if sim0 is None:
                wall0, sim0 = time.time(), t
            lag = (t - sim0) - (time.time() - wall0)
            if lag > 0:
                time.sleep(min(lag, 0.05))
            ros.spin()
        sim.update_visuals()
        simulation_app.update()
        frames += 1
        sim.read_carts()
        sim.update_attachment()
        if local is not None:
            if carts0 is None:
                carts0 = sim.cart_pose.copy()
            if local.update(t) or (args.max_time > 0 and t > args.max_time):
                moved = np.hypot(*(sim.cart_pose[:, :2] - carts0[:, :2]).T)
                order = np.argsort(-moved)[:6]
                local.report.append("carts that moved: " + ", ".join(f"{sim.carts[i]['id']}: {1000 * moved[i]:.0f} mm" for i in order))
                local.report += sim.train.events + [f"simulated {t:.0f} s in {time.time() - wall0:.0f} s"]
                print("\n===== SELFTEST REPORT =====\n" + "\n".join(local.report) + "\n===========================", flush=True)
                with open(os.path.join(HERE, "..", "selftest_report.txt"), "w", encoding="utf-8") as f:
                    f.write("\n".join(local.report))
                break
        if ros:
            ros.publish()
            shot = getattr(ros, "pending_capture", None)
            if shot:
                ros.pending_capture = None
                tr = sim.train
                if shot.startswith("overview"):
                    capture(shot, (21.0, -12.0, 38.0), (21.0, 30.0, 0.0), sim=sim)
                    capture(shot + "_west_hall_top", (10.4, 45.6, 50.0), (10.4, 46.4, 0.0), sim=sim)
                elif shot.split("lowered_at_")[-1] in SHOT_CAMS:
                    eye, target = SHOT_CAMS[shot.split("lowered_at_")[-1]]
                    capture(shot, eye, target, sim=sim)
                else:
                    c, s_ = math.cos(tr.th), math.sin(tr.th)
                    kx, ky = tr.x - c * 0.5, tr.y - s_ * 0.5
                    capture(shot, (kx - 2.6 * s_ - 2.2 * c, ky + 2.6 * c - 2.2 * s_, 2.4), (kx, ky, 0.5), sim=sim)
        if args.max_time > 0 and t > args.max_time:
            print(f"[triorb_sim] max-time reached; robot=({sim.train.x:.2f},{sim.train.y:.2f}) events={sim.train.events}")
            break
        if frames % 600 == 0:
            print(f"[triorb_sim] t={t:.1f}s robot=({sim.train.x:.2f},{sim.train.y:.2f},{math.degrees(sim.train.th):.0f}deg) "
                  f"lift={sim.train.lift_state} hitch={math.degrees(sim.train.hitch_angle):.1f}deg", flush=True)
    app_utils.stop()
    simulation_app.close()


if __name__ == "__main__":
    run()
