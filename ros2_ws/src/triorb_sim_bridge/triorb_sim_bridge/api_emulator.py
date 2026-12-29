"""TriOrb BASE ROS 2 API emulator for the Isaac Sim airport-cargo simulation.

Exposes the TriOrb autonomous-movement interface (names relative to ROS_PREFIX, types from
TriOrb-Inc/TriOrb-ROS2-Types) and drives the simulated robot through /sim/<ns>/cmd_vel.

  sub  {p}/drive/run_vel      triorb_drive_interface/TriorbRunVel3   velocity (robot frame)
  sub  {p}/drive/run_pos      triorb_drive_interface/TriorbRunPos3   relative move (robot frame)
  sub  {p}/drive/set_pos      triorb_drive_interface/TriorbSetPos3   absolute move (map frame)
  srv  {p}/srv/drive/set_pos  triorb_drive_interface/srv/TriorbSetPos3 (returns when finished)
  act  {p}/action/drive/set_path triorb_drive_interface/action/TriorbSetPath
  sub  {p}/drive/align_pos    triorb_drive_interface/TriorbAlignPos3 move relative to a marker
                              (the cage cart's marker id; marker pose comes from the simulator)
  sub  {p}/drive/run_lifter   std_msgs/String "up" | "down"   -> pub {p}/lifter/result "success"
  sub  {p}/drive/pause | restart | stop | wakeup | sleep   std_msgs/Empty
  pub  {p}/drive/state        TriorbRunState (1 Hz)
  pub  {p}/drive/result       TriorbRunResult (once per move)
  pub  {p}/drive/run_pos/result std_msgs/String
  pub  {p}/robot/status       triorb_static_interface/RobotStatus (2 Hz)
  pub  {p}/vslam/robot_pose   triorb_drive_interface/TriorbPos3 (10 Hz; type as in the TriOrb manual v1.2.3)

Assumptions where the public docs are silent (see docs/README):
  * TriorbVel3: vx forward, vy left, vw CCW positive (REP-103).  Set param vel_sign_y / vel_sign_w
    to -1 if the real robot uses right/CW positive (as /drive/std_vector2 does).
  * wakeup/sleep topics and their message type follow the TriOrb manual v1.2.4.
"""

from __future__ import annotations

import json
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String
from triorb_drive_interface.action import TriorbSetPath
from triorb_drive_interface.msg import (
    TriorbAlignPos3,
    TriorbPos3,
    TriorbRunPos3,
    TriorbRunResult,
    TriorbRunState,
    TriorbRunVel3,
    TriorbSetPos3,
)
from triorb_drive_interface.srv import TriorbSetPos3 as TriorbSetPos3Srv
from triorb_static_interface.msg import RobotStatus

NAV_SUCCESS, FORCE_STOP, NAV_FAILED, TIMEOUT_FAILED, REJECT = 6, 4, 5, 0, 255
WHEEL_R = 0.18          # omni-ball distance from the centre (for the wheel-speed limit)
V_MAX, W_MAX = 0.65, 3.0


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Goal:
    def __init__(self, x, y, th, speed, setting, request_id=0, kind="set_pos", safety=True, final=True):
        self.x, self.y, self.th = x, y, th
        self.vxy = speed.xy if speed is not None and speed.xy > 0 else 0.5
        self.w = speed.w if speed is not None and speed.w > 0 else 1.0
        acc = speed.acc if speed is not None and speed.acc > 0 else 800
        self.acc = min(V_MAX, self.vxy) / (acc / 1000.0)
        tx = setting.tx if setting is not None and setting.tx > 0 else (0.01 if final else 0.12)
        ty = setting.ty if setting is not None and setting.ty > 0 else (0.01 if final else 0.12)
        tr = setting.tr if setting is not None and setting.tr > 0 else (1.0 if final else 12.0)
        self.tol = (tx, ty, math.radians(tr))
        self.timeout = (setting.timeout_ms / 1000.0) if setting is not None and setting.timeout_ms > 0 else 120.0
        self.request_id = request_id
        self.kind = kind
        self.safety = safety
        self.final = final
        self.t0 = time.monotonic()
        self.done = threading.Event()
        self.result = None


class TriOrbApiEmulator(Node):
    def __init__(self):
        super().__init__("triorb_api_emulator")
        self.declare_parameter("ros_prefix", "/triorb01")
        self.declare_parameter("sim_ns", "triorb01")
        self.declare_parameter("vel_sign_y", 1.0)
        self.declare_parameter("vel_sign_w", 1.0)
        self.declare_parameter("safety_stop_dist", 0.45)
        self.declare_parameter("safety_slow_dist", 1.2)
        p = self.get_parameter("ros_prefix").value.rstrip("/")
        ns = self.get_parameter("sim_ns").value
        self.sy = float(self.get_parameter("vel_sign_y").value)
        self.sw = float(self.get_parameter("vel_sign_w").value)
        self.stop_d = float(self.get_parameter("safety_stop_dist").value)
        self.slow_d = float(self.get_parameter("safety_slow_dist").value)
        cbg = ReentrantCallbackGroup()
        self.lock = threading.RLock()

        # robot state (from the simulator)
        self.pose = None            # x, y, th
        self.vel = (0.0, 0.0, 0.0)
        self.scan = None
        self.sim_state = {}
        self.carts = {}
        self.awake = True
        self.paused = False
        self.goal: Goal | None = None
        self.vel_cmd = None          # (vx, vy, w, t)
        self.cur_cmd = [0.0, 0.0, 0.0]
        self.last_state = 0
        self.last_goal_pos = TriorbPos3()
        self.safety_active = False
        self.battery = 0.95

        # sim side
        self.pub_cmd = self.create_publisher(Twist, f"/sim/{ns}/cmd_vel", 10)
        self.pub_lift_sim = self.create_publisher(String, f"/sim/{ns}/lifter_cmd", 10)
        self.create_subscription(Odometry, f"/sim/{ns}/odom", self.on_odom, 10, callback_group=cbg)
        self.create_subscription(LaserScan, f"/sim/{ns}/scan", self.on_scan, 5, callback_group=cbg)
        self.create_subscription(String, f"/sim/{ns}/state", self.on_sim_state, 10, callback_group=cbg)
        self.create_subscription(String, "/sim/carts", self.on_carts, 2, callback_group=cbg)

        # TriOrb API
        self.create_subscription(TriorbRunVel3, f"{p}/drive/run_vel", self.on_run_vel, 10, callback_group=cbg)
        self.create_subscription(Twist, f"{p}/cmd_vel", self.on_twist, 10, callback_group=cbg)   # convenience (teleop)
        self.create_subscription(TriorbRunPos3, f"{p}/drive/run_pos", self.on_run_pos, 10, callback_group=cbg)
        self.create_subscription(TriorbSetPos3, f"{p}/drive/set_pos", self.on_set_pos_topic, 10, callback_group=cbg)
        self.create_subscription(TriorbAlignPos3, f"{p}/drive/align_pos", self.on_align_pos, 10, callback_group=cbg)
        self.create_subscription(String, f"{p}/drive/run_lifter", self.on_lifter, 10, callback_group=cbg)
        for name, fn in (("pause", self.on_pause), ("restart", self.on_restart), ("stop", self.on_stop),
                         ("wakeup", self.on_wakeup), ("sleep", self.on_sleep)):
            self.create_subscription(Empty, f"{p}/drive/{name}", fn, 10, callback_group=cbg)
        self.create_service(TriorbSetPos3Srv, f"{p}/srv/drive/set_pos", self.srv_set_pos, callback_group=cbg)
        self.action = ActionServer(self, TriorbSetPath, f"{p}/action/drive/set_path", execute_callback=self.exec_set_path,
                                   goal_callback=lambda g: GoalResponse.ACCEPT, cancel_callback=lambda g: CancelResponse.ACCEPT,
                                   callback_group=cbg)
        self.pub_state = self.create_publisher(TriorbRunState, f"{p}/drive/state", 10)
        self.pub_result = self.create_publisher(TriorbRunResult, f"{p}/drive/result", 10)
        self.pub_runpos_result = self.create_publisher(String, f"{p}/drive/run_pos/result", 10)
        self.pub_lifter_result = self.create_publisher(String, f"{p}/lifter/result", 10)
        self.pub_status = self.create_publisher(RobotStatus, f"{p}/robot/status", 10)
        self.pub_pose = self.create_publisher(TriorbPos3, f"{p}/vslam/robot_pose", 10)

        self.lifter_wait = None
        self.create_timer(0.02, self.control_step, callback_group=cbg)
        self.create_timer(1.0, self.publish_state, callback_group=cbg)
        self.create_timer(0.5, self.publish_status, callback_group=cbg)
        self.create_timer(0.1, self.publish_pose, callback_group=cbg)
        self.get_logger().info(f"TriOrb API emulator ready: prefix '{p}', sim namespace '/sim/{ns}'")

    # ------------------------------------------------------------------ sim inputs
    def on_odom(self, m: Odometry):
        q = m.pose.pose.orientation
        th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, th)
            self.vel = (m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z)

    def on_scan(self, m: LaserScan):
        self.scan = m

    def on_sim_state(self, m: String):
        st = json.loads(m.data)
        prev = self.sim_state.get("lift_state")
        self.sim_state = st
        if self.lifter_wait and st.get("lift_state") == self.lifter_wait and prev != st.get("lift_state"):
            self.lifter_wait = None
            self.pub_lifter_result.publish(String(data="success"))

    def on_carts(self, m: String):
        self.carts = json.loads(m.data)

    # ------------------------------------------------------------------ API inputs
    def _reject(self, request_id=0, why=""):
        r = self._result(False, REJECT, request_id)
        self.pub_result.publish(r)
        self.get_logger().warn(f"rejected: {why}")
        return r

    def on_run_vel(self, m: TriorbRunVel3):
        if not self.awake:
            return
        with self.lock:
            self.goal = None
            self.vel_cmd = (m.velocity.vx, self.sy * m.velocity.vy, self.sw * m.velocity.vw, time.monotonic())

    def on_twist(self, m: Twist):
        if not self.awake:
            return
        with self.lock:
            self.goal = None
            self.vel_cmd = (m.linear.x, m.linear.y, m.angular.z, time.monotonic())

    def on_run_pos(self, m: TriorbRunPos3):
        if self.pose is None or not self.awake:
            return self._reject(0, "no pose / sleeping")
        x, y, th = self.pose
        c, s = math.cos(th), math.sin(th)
        dx, dy = m.position.x, self.sy * m.position.y
        self.start_goal(Goal(x + c * dx - s * dy, y + s * dx + c * dy, th + self.sw * math.radians(m.position.deg), m.speed, None, kind="run_pos"))

    def _goal_from_setpos(self, sp: TriorbSetPos3, final=True, safety=True):
        pos = sp.pos.position
        return Goal(pos.x, pos.y, math.radians(pos.deg), sp.pos.speed, sp.setting, sp.request_id, final=final, safety=safety)

    def on_set_pos_topic(self, m: TriorbSetPos3):
        if not self.awake:
            return self._reject(m.request_id, "sleeping")
        self.start_goal(self._goal_from_setpos(m))

    def on_align_pos(self, m: TriorbAlignPos3):
        """Marker-relative positioning.  The cage cart's marker frame = cart frame (x: insertion axis).
        position[0] is the robot pose wanted in that frame.  The safety field is muted while docking."""
        if not m.marker_id or not m.position:
            return self._reject(0, "align_pos without marker/position")
        cart = self.carts.get(str(m.marker_id[0]))
        if cart is None:
            return self._reject(0, f"marker {m.marker_id[0]} not visible")
        cx, cy, _, cyaw = cart[:4]
        rp = m.position[0]
        c, s = math.cos(cyaw), math.sin(cyaw)
        g = Goal(cx + c * rp.x - s * rp.y, cy + s * rp.x + c * rp.y, cyaw + math.radians(rp.deg), m.speed, m.setting,
                 kind="align_pos", safety=False)
        self.start_goal(g)

    def on_lifter(self, m: String):
        cmd = m.data.strip().lower()
        if cmd not in ("up", "down"):
            return
        self.lifter_wait = cmd
        self.pub_lift_sim.publish(String(data=cmd))
        if self.sim_state.get("lift_state") == cmd:
            self.lifter_wait = None
            self.pub_lifter_result.publish(String(data="success"))

    def on_pause(self, _):
        self.paused = True

    def on_restart(self, _):
        self.paused = False

    def on_stop(self, _):
        with self.lock:
            self.vel_cmd = None
            if self.goal is not None:
                self.finish(False, FORCE_STOP)

    def on_wakeup(self, _):
        self.awake = True

    def on_sleep(self, _):
        self.on_stop(None)
        self.awake = False

    # ------------------------------------------------------------------ goals
    def start_goal(self, g: Goal):
        with self.lock:
            if self.goal is not None and not self.goal.done.is_set():
                self.finish(False, FORCE_STOP)          # a new order replaces the running one
            self.vel_cmd = None
            self.goal = g
            self.last_goal_pos = TriorbPos3(x=float(g.x), y=float(g.y), deg=float(math.degrees(g.th)))
            self.last_state = 1
        return g

    def _result(self, ok, info, request_id=0):
        r = TriorbRunResult()
        r.request_id = request_id
        r.success = ok
        r.info = info
        if self.pose:
            r.position = TriorbPos3(x=float(self.pose[0]), y=float(self.pose[1]), deg=float(math.degrees(self.pose[2])))
        return r

    def finish(self, ok, info):
        g = self.goal
        if g is None:
            return
        g.result = self._result(ok, info, g.request_id)
        self.goal = None
        self.last_state = 3 if ok else 4
        if g.final or not ok:
            self.pub_result.publish(g.result)
        if g.kind == "run_pos":
            self.pub_runpos_result.publish(String(data="done" if ok else "failed"))
        g.done.set()
        self._send(0.0, 0.0, 0.0)

    def _send(self, vx, vy, w):
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(w)
        self.pub_cmd.publish(t)

    def _safety_scale(self, vxw, vyw):
        """Slow/stop on obstacles in the direction of travel (protective field emulation).
        The rear is hidden by the dolly, so pushing backwards is not protected."""
        if self.scan is None or self.pose is None:
            return 1.0
        sp = math.hypot(vxw, vyw)
        if sp < 1e-3:
            return 1.0
        heading = math.atan2(vyw, vxw) - self.pose[2]
        m = self.scan
        dmin = float("inf")
        for i, r in enumerate(m.ranges):
            a = m.angle_min + i * m.angle_increment
            if abs(a) > math.radians(125):       # the dolly and its cage stand there: this sector is blind
                continue
            if abs(wrap(a - heading)) < math.radians(35) and r == r and r < dmin:
                dmin = r
        if dmin < self.stop_d:
            return 0.0
        if dmin < self.slow_d:
            return 0.3
        return 1.0

    def control_step(self):
        with self.lock:
            if self.pose is None:
                return
            x, y, th = self.pose
            if not self.awake or self.paused:
                self._send(0, 0, 0)
                self.safety_active = False
                if self.paused and self.goal is not None:
                    self.last_state = 2
                return
            if self.goal is None:
                if self.vel_cmd is not None:
                    vx, vy, w, t0 = self.vel_cmd
                    if time.monotonic() - t0 > 1.0:          # command watchdog
                        self.vel_cmd = None
                        self._send(0, 0, 0)
                        return
                    c, s = math.cos(th), math.sin(th)
                    k = self._safety_scale(c * vx - s * vy, s * vx + c * vy)
                    self.safety_active = k < 1.0
                    self._send(vx * k, vy * k, w * k)
                return
            g = self.goal
            if time.monotonic() - g.t0 > g.timeout:
                self.finish(False, TIMEOUT_FAILED)
                return
            ex, ey, eth = g.x - x, g.y - y, wrap(g.th - th)
            c, s = math.cos(th), math.sin(th)
            lx, ly = c * ex + s * ey, -s * ex + c * ey          # error in robot frame
            if abs(lx) <= g.tol[0] and abs(ly) <= g.tol[1] and abs(eth) <= g.tol[2]:
                self.finish(True, NAV_SUCCESS)
                return
            dist = math.hypot(ex, ey)
            vmax = min(g.vxy, V_MAX)
            v = min(vmax, math.sqrt(2 * g.acc * dist) * 0.9, 1.5 * dist + 0.02) if g.final else vmax
            w = max(-g.w, min(g.w, 2.0 * eth))
            # omni-wheel limit: translation + rotation share the wheel speed budget
            if v + WHEEL_R * abs(w) > V_MAX:
                k = V_MAX / (v + WHEEL_R * abs(w))
                v, w = v * k, w * k
            vxw, vyw = (ex / dist * v, ey / dist * v) if dist > 1e-6 else (0.0, 0.0)
            k = self._safety_scale(vxw, vyw) if g.safety else 1.0
            self.safety_active = k < 1.0
            self._send((c * vxw + s * vyw) * k, (-s * vxw + c * vyw) * k, w * (k if k > 0 else 0.0))

    # ------------------------------------------------------------------ blocking APIs
    def _wait(self, g: Goal, handle=None, way_idx=0):
        while not g.done.wait(0.1):
            if handle is not None:
                if handle.is_cancel_requested:
                    with self.lock:
                        if self.goal is g:
                            self.finish(False, FORCE_STOP)
                    return g.result
                fb = TriorbSetPath.Feedback()
                fb.way_idx = way_idx
                if self.pose:
                    fb.now = TriorbPos3(x=float(self.pose[0]), y=float(self.pose[1]), deg=float(math.degrees(self.pose[2])))
                handle.publish_feedback(fb)
        return g.result

    def srv_set_pos(self, req, res):
        if not self.awake:
            res.result = self._reject(req.pos.request_id, "sleeping")
            return res
        g = self.start_goal(self._goal_from_setpos(req.pos))
        res.result = self._wait(g)
        return res

    def exec_set_path(self, handle):
        path = list(handle.request.path)
        result = TriorbSetPath.Result()
        for i, sp in enumerate(path):
            g = self.start_goal(self._goal_from_setpos(sp, final=(i == len(path) - 1)))
            r = self._wait(g, handle, i)
            if r is None or not r.success:
                result.result = r if r is not None else self._result(False, NAV_FAILED)
                if handle.is_cancel_requested:
                    handle.canceled()
                else:
                    handle.abort()
                return result
        result.result = r
        handle.succeed()
        return result

    # ------------------------------------------------------------------ status
    def publish_state(self):
        m = TriorbRunState()
        m.goal_pos = self.last_goal_pos
        m.state = self.last_state if self.goal is None else (2 if self.paused else 1)
        m.cap_vxy, m.cap_vw = V_MAX, W_MAX
        self.pub_state.publish(m)

    def publish_status(self):
        m = RobotStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        moving = self.pose is not None and (abs(self.vel[0]) + abs(self.vel[1]) + abs(self.vel[2])) > 1e-3
        st = 0x0001 | 0x1000
        if self.awake:
            st |= 0x8000
        if moving:
            st |= 0x2000
        if self.goal is not None:
            st |= 0x0080
        if self.safety_active:
            st |= 0x0400 | (0x0100 if moving is False else 0)
        if self.last_state == 3:
            st |= 0x0200
        m.state = st
        self.battery = max(0.05, self.battery - (2e-5 if moving else 2e-6))
        m.battery = self.battery
        m.voltage = 46.0 + 8.0 * self.battery
        m.auto_mode = True
        self.pub_status.publish(m)

    def publish_pose(self):
        if self.pose is None:
            return
        m = TriorbPos3()
        m.x, m.y, m.deg = float(self.pose[0]), float(self.pose[1]), float(math.degrees(self.pose[2]))
        self.pub_pose.publish(m)


def main():
    rclpy.init()
    node = TriOrbApiEmulator()
    ex = MultiThreadedExecutor(num_threads=6)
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
