"""A-method (全輪リフト牽引式) full export flow using only the TriOrb ROS 2 API.

Full export flow, one TriOrb + lift dolly doing every role in turn (steps in routes.py):
  R1 feed transport           unloading area -> belt-conveyor infeed (staff unload the parcels)
  R4 empty-cart return        infeed -> unloading area
  R2 post-inspection transport X-ray exit -> free storage slot
  R3 ULD supply               storage -> ULD build-up station (staff load the ULD)
  R4 empty-cart return        ULD station -> unloading area, then back to the parking spot

The dolly has no drive motor.  This node plans its path (tow_planner.py) and drives only the TriOrb:
  wake up {p}/drive/wakeup, drive {p}/drive/run_vel (closed loop, one command per pose message),
  lift / lower {p}/drive/run_lifter "up" | "down".
Inputs of the loop: the TriOrb pose {p}/vslam/robot_pose and the hitch angle.  The hitch angle comes from
the simulator (/sim/triorb01/state); the real dolly needs an angle sensor on the pin for it.
Staff actions are simulated on /sim/cart_cargo.
"""


from __future__ import annotations

import csv
import datetime
import json
import math
import os
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String
from triorb_drive_interface.msg import TriorbPos3, TriorbRunVel3, TriorbSpeed

from triorb_sim_bridge import routes as R
from triorb_sim_bridge import tow_planner as T


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def speed(xy, w=1.0, acc=800, dec=800):
    s = TriorbSpeed()
    s.xy, s.w, s.acc, s.dec = float(xy), float(w), int(acc), int(dec)
    return s


class AMethodMission(Node):
    def __init__(self):
        super().__init__("a_method_mission")
        self.declare_parameter("ros_prefix", "/triorb01")
        self.declare_parameter("cart_id", 100)
        self.declare_parameter("staff_seconds", 8.0)      # time the staff need to unload / load a cart
        self.declare_parameter("start_delay", 3.0)
        self.declare_parameter("log_dir", "")                 # "" = no flight recorder
        p = self.get_parameter("ros_prefix").value.rstrip("/")
        cbg = ReentrantCallbackGroup()
        self.pose = None
        self.carts = {}
        self.sim = {}
        self.results = []
        self.lifter_done = threading.Event()
        self.pose_evt = threading.Event()

        self.create_subscription(TriorbPos3, f"{p}/vslam/robot_pose", self.on_pose, 10, callback_group=cbg)
        self.create_subscription(String, "/sim/carts", lambda m: setattr(self, "carts", json.loads(m.data)), 2, callback_group=cbg)
        self.create_subscription(String, "/sim/triorb01/state", lambda m: setattr(self, "sim", json.loads(m.data)), 10, callback_group=cbg)
        self.create_subscription(String, f"{p}/lifter/result", lambda m: self.lifter_done.set(), 10, callback_group=cbg)
        self.pub_wakeup = self.create_publisher(Empty, f"{p}/drive/wakeup", 10)
        self.pub_lifter = self.create_publisher(String, f"{p}/drive/run_lifter", 10)
        self.pub_vel = self.create_publisher(TriorbRunVel3, f"{p}/drive/run_vel", 10)
        self.pub_status = self.create_publisher(String, f"{p}/mission/status", 10)
        self.pub_cargo = self.create_publisher(String, "/sim/cart_cargo", 10)
        self.pub_capture = self.create_publisher(String, "/sim/capture", 10)   # screenshots (sim --capture)

        # --- flight recorder: 10 Hz state rows + an event list (API calls, picks, drops) for the trajectory figures
        self.phase_no, self.phase, self.step_i, self.step_kind = 0, "", -1, ""
        self.odom = None
        self.scan_min = None
        self.t0 = time.time()
        self.log_dir = str(self.get_parameter("log_dir").value or "")
        self.f_rows = self.f_events = None
        if self.log_dir:
            os.makedirs(self.log_dir, exist_ok=True)
            self.f_rows = open(os.path.join(self.log_dir, "trajectory.csv"), "w", newline="")
            self.w_rows = csv.writer(self.f_rows)
            self.w_rows.writerow(["t", "t_sim", "phase_no", "phase", "step_i", "step", "x", "y", "yaw_deg", "vx", "vy", "vw",
                                  "dolly_x", "dolly_y", "dolly_yaw_deg", "hitch_angle_deg", "lift_state",
                                  "lift_h", "attached_cart", "scan_min"])
            self.f_events = open(os.path.join(self.log_dir, "events.csv"), "w", newline="")
            self.w_events = csv.writer(self.f_events)
            self.w_events.writerow(["t", "t_sim", "phase_no", "phase", "step_i", "event", "detail"])
            self.create_subscription(Odometry, "/sim/triorb01/odom", self.on_odom, 10, callback_group=cbg)
            self.create_subscription(LaserScan, "/sim/triorb01/scan", self.on_scan, 5, callback_group=cbg)
            self.create_timer(0.1, self.rec_tick, callback_group=cbg)
            self.get_logger().info(f"flight recorder -> {self.log_dir}")
        threading.Thread(target=self.run, daemon=True).start()

    # ------------------------------------------------------------------ io
    def on_pose(self, m):
        self.pose = (m.x, m.y, math.radians(m.deg))
        self.pose_evt.set()

    def say(self, text):
        self.get_logger().info(text)
        self.pub_status.publish(String(data=text))
        self.ev("say", text)

    # ------------------------------------------------------------------ recorder
    def on_odom(self, m):
        q = m.pose.pose.orientation
        self.odom = (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y,
                     math.degrees(2 * math.atan2(q.z, q.w)), m.twist.twist.linear.x, m.twist.twist.linear.y,
                     m.twist.twist.angular.z)

    def on_scan(self, m):
        r = [v for v in m.ranges if math.isfinite(v) and v > 0.0]
        self.scan_min = min(r) if r else None

    def t_sim(self):
        return round(self.odom[0], 3) if self.odom else self.sim.get("t")

    def rec_tick(self):
        if not self.f_rows or not self.odom:
            return
        s = self.sim
        d = s.get("dolly") or [None, None, None]
        self.w_rows.writerow([round(time.time() - self.t0, 3), round(self.odom[0], 3), self.phase_no, self.phase,
                              self.step_i, self.step_kind, *[round(v, 4) for v in self.odom[1:]],
                              d[0], d[1], None if d[2] is None else round(math.degrees(d[2]), 2),
                              s.get("hitch_angle_deg"), s.get("lift_state"),
                              s.get("lift_h"), s.get("attached_cart"),
                              None if self.scan_min is None else round(self.scan_min, 3)])
        self.f_rows.flush()

    def ev(self, event, detail=""):
        if not self.f_events:
            return
        if not isinstance(detail, str):
            detail = json.dumps(detail, ensure_ascii=False)
        self.w_events.writerow([round(time.time() - self.t0, 3), self.t_sim(), self.phase_no, self.phase, self.step_i,
                                event, detail])
        self.f_events.flush()

    def dump(self, name, obj):
        if self.log_dir:
            with open(os.path.join(self.log_dir, name), "w", encoding="utf-8") as f:
                json.dump(obj, f, indent=1, ensure_ascii=False)

    # ------------------------------------------------------------------ primitives
    def send_vel(self, vx, vy, w):
        m = TriorbRunVel3()
        m.speed = speed(0.65, 3.0)
        m.velocity.vx, m.velocity.vy, m.velocity.vw = float(vx), float(vy), float(w)
        self.pub_vel.publish(m)

    def hitch(self):
        return math.radians(self.sim.get("hitch_angle_deg", 0.0))

    def dolly_nominal(self):
        """dolly centre from the TriOrb pose and the hitch angle, heading rounded to the aisle direction"""
        x, y, th = self.pose
        phi = th + self.hitch()
        cx = x + T.PIN_X * math.cos(th) - T.LT * math.cos(phi)
        cy = y + T.PIN_X * math.sin(th) - T.LT * math.sin(phi)
        return cx, cy, math.radians(round(math.degrees(phi) / 90) * 90)

    def drive(self, st, loaded, target=None):
        """Follow one planned leg: one velocity command per pose message."""
        leg = R.make_leg(st, self.dolly_nominal(), loaded, target)
        self.ev("api:run_vel:start", {"kind": st[0], "to": list(st[1:]) if st[0] == "tow" else st[1], "loaded": loaded})
        t0 = last = time.time()
        hmax = 0.0
        while rclpy.ok():
            self.pose_evt.clear()
            if not self.pose_evt.wait(1.0):
                self.send_vel(0, 0, 0)
                raise RuntimeError("no pose for 1 s")
            now = time.time()
            dt, last = min(0.3, max(0.02, now - last)), now
            h = self.hitch()
            hmax = max(hmax, abs(h))
            self.send_vel(*leg.step(self.pose, h, dt))
            if leg.done:
                break
            if now - t0 > 600:
                self.send_vel(0, 0, 0)
                raise RuntimeError("leg timeout")
        self.send_vel(0, 0, 0)
        info = {"kind": st[0], "seconds": round(now - t0, 1), "path_err_mm": round(1000 * leg.max_e, 1),
                "hitch_max_deg": round(math.degrees(hmax), 1)}
        if hasattr(leg, "gates"):
            info["gates"], info["tries"] = leg.gates, leg.tries
        self.ev("api:run_vel:done", info)
        if getattr(leg, "failed", False):
            raise RuntimeError(f"could not line the dolly up: {leg.gates}")
        time.sleep(0.6)

    def lifter(self, cmd):
        self.lifter_done.clear()
        self.ev("api:run_lifter", cmd)
        self.pub_lifter.publish(String(data=cmd))
        if not self.lifter_done.wait(40):
            raise RuntimeError(f"lifter {cmd} timeout")
        self.ev("api:run_lifter:done", cmd)

    def wait_ready(self):
        while rclpy.ok() and (self.pose is None or not self.carts or not self.sim):
            self.say("waiting for the simulator (/sim/carts, /sim/triorb01/state) and the API emulator ...")
            time.sleep(1.0)
        # commands sent before DDS has matched the subscriber are lost without an error
        while rclpy.ok() and any(q.get_subscription_count() == 0 for q in (self.pub_wakeup, self.pub_lifter, self.pub_vel)):
            self.say("waiting for the API emulator to subscribe to the drive topics ...")
            time.sleep(1.0)

    # ------------------------------------------------------------------ mission
    def cart_at(self, spot):
        sx, sy, _ = R.SPOTS[spot]
        return min(self.carts, key=lambda k: math.hypot(self.carts[k][0] - sx, self.carts[k][1] - sy))

    def run(self):
        time.sleep(float(self.get_parameter("start_delay").value))
        self.wait_ready()
        staff_s = float(self.get_parameter("staff_seconds").value)
        t_start = time.time()
        carrying = None
        n = 0
        start_carts = {k: tuple(v[:2]) for k, v in self.carts.items()}
        handled = set()
        self.dump("carts_start.json", self.carts)
        self.dump("run_info.json", {"started": datetime.datetime.now().isoformat(timespec="seconds"),
                                    "v_empty": R.V_EMPTY, "v_loaded": R.V_LOADED, "v_curve": R.V_CURVE, "v_back": R.V_BACK,
                                    "staff_seconds": staff_s, "l_eff": T.L_EFF, "radius": T.RADIUS,
                                    "home": R.HOME, "spots": R.SPOTS,                                     "steps": [list(x) for x in R.STEPS], "start_pose": [self.pose[0], self.pose[1], math.degrees(self.pose[2])]})
        self.ev("mission:start")
        try:
            for i_step, st in enumerate(R.STEPS):
                kind = st[0]
                self.step_i, self.step_kind = i_step, kind
                if kind == "say" and st[1].startswith("["):
                    self.phase_no += 1
                    self.phase = st[1][1:st[1].index("]")]
                self.ev("step:" + kind, list(st[1:]))
                if kind == "say":
                    self.say(st[1])
                elif kind == "wake":
                    self.ev("api:wakeup")
                    self.pub_wakeup.publish(Empty())
                elif kind in ("tow", "place"):
                    self.drive(st, bool(carrying))
                elif kind == "dock":
                    cid = self.cart_at(st[1])
                    cx, cy, _, cyaw = self.carts[cid][:4]
                    ref = math.radians(R.SPOTS[st[1]][2])
                    self.say(f"     push the dolly back under cart {cid} at {st[1]} ({cx:.2f}, {cy:.2f})")
                    self.drive(st, False, (cx, cy, ref + wrap(2 * (cyaw - ref)) / 2))   # a cart looks the same from both ends
                elif kind == "lift":
                    self.lifter("up")
                    time.sleep(0.5)
                    carrying = str(self.sim.get("attached_cart"))
                    if carrying in ("None", ""):
                        raise RuntimeError(f"no cart on the deck (state {self.sim})")
                    handled.add(carrying)
                    c, d, off = self.carts.get(carrying), self.sim.get("dolly"), None
                    if c and d:
                        ex, ey = math.cos(c[3]), math.sin(c[3])
                        rx, ry = d[0] - c[0], d[1] - c[1]
                        off = {"lon_mm": round(1000 * (rx * ex + ry * ey), 1), "lat_mm": round(1000 * (-rx * ey + ry * ex), 1),
                               "yaw_deg": round((math.degrees(d[2] - c[3]) + 90) % 180 - 90, 2)}
                    self.ev("pick", {"cart": carrying, "cart_pose": c[:4] if c else None, "dolly_cart_offset": off,
                                     "lift_h": self.sim.get("lift_h")})
                    self.say(f"     lift: cart {carrying} raised, all casters off the floor")
                elif kind == "lower":
                    self.lifter("down")
                    time.sleep(1.0)
                    c = self.carts[carrying]
                    sx, sy, _ = R.SPOTS[st[1]]
                    n += 1
                    self.ev("drop", {"cart": carrying, "spot": st[1], "target": [sx, sy], "cart_pose": c[:4],
                                     "error_mm": round(1000 * math.hypot(c[0] - sx, c[1] - sy), 1), "n": n})
                    self.say(f"     lower: cart {carrying} at {st[1]} ({c[0]:.3f}, {c[1]:.3f}), "
                             f"error {1000 * math.hypot(c[0] - sx, c[1] - sy):.0f} mm")
                    carrying = None
                    self.pub_capture.publish(String(data=f"{n:02d}_lowered_at_{st[1]}"))
                    time.sleep(1.0)
                elif kind == "cargo":
                    cid = self.cart_at(st[1])
                    self.ev("staff", {"cart": int(cid), "loaded": bool(st[2]), "seconds": staff_s, "text": st[3]})
                    self.say(f"     staff ({staff_s:.0f} s): {st[3]}")
                    time.sleep(staff_s)
                    self.pub_cargo.publish(String(data=json.dumps({"id": int(cid), "loaded": bool(st[2])})))
                    time.sleep(0.5)
            moved = [(math.hypot(self.carts[k][0] - x0, self.carts[k][1] - y0), k) for k, (x0, y0) in start_carts.items()
                     if k not in handled and k in self.carts]
            dmax, kmax = max(moved) if moved else (0.0, "-")
            self.say(f"     other cage carts: largest displacement {1000 * dmax:.0f} mm (cart {kmax})")
            self.pub_capture.publish(String(data="overview_end"))
            self.dump("carts_end.json", self.carts)
            self.ev("mission:end", {"moves": n, "seconds": round(time.time() - t_start, 1),
                                    "other_cart_max_mm": round(1000 * dmax, 1), "other_cart_max_id": kmax})
            self.say(f"=== full flow finished: {n} cart moves (R1, R4, R2, R3, R4) in {time.time() - t_start:.0f} s ===")
        except Exception as e:  # noqa: BLE001
            self.ev("mission:abort", str(e))
            self.say(f"!!! mission aborted: {e}")
        for f in (self.f_rows, self.f_events):
            if f:
                f.flush()


def main():
    rclpy.init()
    node = AMethodMission()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
