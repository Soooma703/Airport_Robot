"""Path planning and path following for a TriOrb that tows an unpowered dolly on a free yaw pin.

Pure Python (no ROS, no simulator), used by the mission node and by the checks in scripts/.

The dolly has four swivel casters and no fixed axle.  In the physics simulation (scripts/test_towing.py) the
front casters give way first and the dolly trails about its rear casters, 0.91 m behind the pin (the dolly centre
is only 0.56 m behind it).  So the path is planned for the rear caster line A: wherever A goes with a
continuous curvature, the pin has to be at A + L_EFF along the dolly heading, and the TriOrb is placed so
that its pin is there.  The TriOrb is omnidirectional, so its own yaw is free: it is used to keep the
hitch angle inside the range reviewed in the CAD (25 deg).
"""
import math

PIN_X = -0.315          # hitch pin in the TriOrb frame
LT = 0.560              # pin -> dolly / cart centre
L_EFF = 0.91            # pin -> line of the rear casters
HITCH_MAX = math.radians(18.0)      # planned hitch angle (review range of the CAD: 25 deg)
RADIUS, RAMP = 1.20, 0.50           # corner radius of A, length of the curvature ramp
DS = 0.02


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _corner(delta, radius=RADIUS, ramp=RAMP):
    """Curvature samples of a ramp-arc-ramp corner and its tangent length."""
    k = 1.0 / radius
    arc = abs(delta) / k - ramp
    if arc < 0:
        k, arc = abs(delta) / ramp, 0.0
    L = 2 * ramp + arc
    n = max(8, int(math.ceil(L / DS)))
    h = L / n
    ks = []
    for i in range(n):
        s = (i + 0.5) * h
        ks.append(k * min(1.0, s / ramp, (L - s) / ramp))
    scale = abs(delta) / (sum(ks) * h)
    ks = [math.copysign(q * scale, delta) for q in ks]
    x = y = a = 0.0
    for q in ks:
        x += math.cos(a + q * h / 2) * h
        y += math.sin(a + q * h / 2) * h
        a += q * h
    return ks, h, x - y / math.tan(delta) if abs(abs(delta) - math.pi / 2) > 1e-9 else x


class Path:
    """Samples of A: s, x, y, phi, kappa.  direction +1 tow, -1 push back (phi is always the dolly heading)."""

    def __init__(self, direction):
        self.dir = direction
        self.s, self.x, self.y, self.phi, self.k = [], [], [], [], []

    def add(self, x, y, phi, k):
        self.s.append(0.0 if not self.s else self.s[-1] + math.hypot(x - self.x[-1], y - self.y[-1]))
        self.x.append(x); self.y.append(y); self.phi.append(phi); self.k.append(k)

    @property
    def length(self):
        return self.s[-1]

    def train(self, i):
        """planned poses (robot, dolly centre) at sample i"""
        c, s = math.cos(self.phi[i]), math.sin(self.phi[i])
        px, py = self.x[i] + L_EFF * c, self.y[i] + L_EFF * s
        th = self.phi[i] + (hitch_offset(self.k[i]) if self.dir > 0 else 0.0)
        rob = (px - PIN_X * math.cos(th), py - PIN_X * math.sin(th), th)
        return rob, (px - LT * c, py - LT * s, self.phi[i])


def hitch_offset(k):
    """TriOrb yaw relative to the dolly in a curve: towards the pin's direction of travel, limited."""
    return max(-HITCH_MAX, min(HITCH_MAX, math.atan(L_EFF * k)))


def plan_tow(start, points, radius=RADIUS):
    """start = (x, y, phi) of the dolly centre, points = corners ..., end (dolly centre at the end)."""
    d = L_EFF - LT
    x, y, phi = start
    ax, ay = x - d * math.cos(phi), y - d * math.sin(phi)
    pts = [(ax, ay)] + [tuple(p) for p in points]
    heads = [math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0]) for i in range(len(pts) - 1)]
    if abs(wrap(heads[0] - phi)) > math.radians(3):
        raise ValueError(f"first leg must continue along the dolly heading ({math.degrees(phi):.0f} deg), got {math.degrees(heads[0]):.0f}")
    ex, ey = pts[-1]
    pts[-1] = (ex - d * math.cos(heads[-1]), ey - d * math.sin(heads[-1]))
    p = Path(+1)
    cur = pts[0]
    p.add(cur[0], cur[1], heads[0], 0.0)

    def straight(to, h):
        L = (to[0] - p.x[-1]) * math.cos(h) + (to[1] - p.y[-1]) * math.sin(h)
        if L < -0.005:
            raise ValueError(f"corners too close: {-L:.2f} m missing before ({to[0]:.2f}, {to[1]:.2f})")
        n = max(1, int(math.ceil(L / DS)))
        x0, y0 = p.x[-1], p.y[-1]
        for i in range(1, n + 1):
            if L > 1e-6:
                p.add(x0 + (to[0] - x0) * i / n, y0 + (to[1] - y0) * i / n, h, 0.0)

    for i in range(1, len(pts) - 1):
        delta = wrap(heads[i] - heads[i - 1])
        ks, h, T = _corner(delta, radius)
        straight((pts[i][0] - T * math.cos(heads[i - 1]), pts[i][1] - T * math.sin(heads[i - 1])), heads[i - 1])
        a = heads[i - 1]
        px, py = p.x[-1], p.y[-1]
        for q in ks:
            px += math.cos(a + q * h / 2) * h
            py += math.sin(a + q * h / 2) * h
            a += q * h
            p.add(px, py, a, q)
    straight(pts[-1], heads[-1])
    return p


def plan_back(start, target):
    """Straight push: target = (x, y, phi) of the dolly centre; the line is the axis of the target."""
    d = L_EFF - LT
    tx, ty, phi = target
    c, s = math.cos(phi), math.sin(phi)
    L = (start[0] - tx) * c + (start[1] - ty) * s
    if L <= 0:
        raise ValueError("the target is not behind the dolly")
    p = Path(-1)
    n = max(1, int(math.ceil(L / DS)))
    for i in range(n + 1):
        r = L * (1 - i / n) - d
        p.add(tx + r * c, ty + r * s, phi, 0.0)
    return p


class Follower:
    """Velocity command for the TriOrb from its own pose and the hitch angle (nothing else is measured)."""

    # control while pushing: crab limit, filter, yaw limit, gain factor
    B_DELTA, B_FILT, B_OM, B_GAIN = 0.10, 0.2, 1.1, 1.0

    def __init__(self, path, v_max, v_curve=0.25, acc=0.25, v_end=0.05, end_zone=0.0, tol=0.004, creep=(0.0, 0.0)):
        self.p, self.tol, self.i, self.done = path, tol, 0, False
        n = len(path.s)
        lim = []
        for i in range(n):
            v = v_max
            if abs(path.k[i]) > 1e-6:
                v = min(v, v_curve + (v_max - v_curve) * max(0.0, 1 - abs(path.k[i]) * RADIUS))
            if end_zone and path.length - path.s[i] < end_zone:
                v = min(v, 0.10)
            if path.s[i] < creep[1]:         # slow while the casters turn over to the new direction
                v = min(v, creep[0])
            lim.append(v)
        lim[-1] = 0.0
        for i in range(n - 2, -1, -1):
            lim[i] = min(lim[i], math.sqrt(lim[i + 1] ** 2 + 2 * acc * (path.s[i + 1] - path.s[i])))
        self.creep = creep
        self.lim, self.acc, self.v = lim, acc, 0.0
        self.max_e = self.max_psi = 0.0
        self.gain = (2.0, 2.6) if path.dir > 0 else (3.0, 3.4)
        self.e = self.psi = 0.0
        # The rear casters keep the direction they last rolled in (their swivels stick a little), so the rear
        # end can run slightly sideways ("crab").  delta = that direction relative to the dolly, measured from
        # the last few centimetres of motion.
        self.delta, self.hist = 0.0, []

    def calm(self):
        return self.p.dir < 0 or self.p.s[self.i] < self.creep[1]

    def _observe(self, bx, by, phi):
        self.hist.append((bx, by, phi))
        while len(self.hist) > 2 and math.hypot(bx - self.hist[1][0], by - self.hist[1][1]) > 0.06:
            self.hist.pop(0)
        x0, y0, phi0 = self.hist[0]
        d = math.hypot(bx - x0, by - y0)
        if d < 0.03:
            return
        m = phi0 + wrap(phi - phi0) / 2
        lon = (bx - x0) * math.cos(m) + (by - y0) * math.sin(m)
        lat = -(bx - x0) * math.sin(m) + (by - y0) * math.cos(m)
        if lon * self.p.dir > 0.5 * d:
            raw = math.atan(lat / lon)
            lim, k = (self.B_DELTA, self.B_FILT) if self.calm() else (0.35, 0.5)
            self.delta += k * (max(-lim, min(lim, raw)) - self.delta)

    def step(self, robot, hitch, dt):
        """robot = (x, y, yaw), hitch = dolly yaw - TriOrb yaw.  Returns (vx, vy, w) in the TriOrb frame."""
        p = self.p
        x, y, th = robot
        phi = th + hitch
        px, py = x + PIN_X * math.cos(th), y + PIN_X * math.sin(th)
        ax, ay = px - L_EFF * math.cos(phi), py - L_EFF * math.sin(phi)
        best, i = 1e9, self.i
        for j in range(self.i, min(len(p.s), self.i + 40)):
            d = (p.x[j] - ax) ** 2 + (p.y[j] - ay) ** 2
            if d < best:
                best, i = d, j
        self.i = i
        c, s = math.cos(p.phi[i]), math.sin(p.phi[i])
        lon = ((ax - p.x[i]) * c + (ay - p.y[i]) * s) * p.dir       # progress past the sample
        self._observe(ax, ay, phi)
        chi = phi + self.delta                                     # direction in which the rear end really runs
        # steer the dolly CENTRE onto the line: with a crab angle the rear end has to run beside it
        self.e = -(ax - p.x[i]) * s + (ay - p.y[i]) * c - (L_EFF - LT) * math.sin(self.delta)
        self.psi = wrap(chi - p.phi[i])
        self.max_e, self.max_psi = max(self.max_e, abs(self.e)), max(self.max_psi, abs(self.psi))
        left = p.length - p.s[i] - lon
        if left <= self.tol or self.done:
            self.done = True
            return 0.0, 0.0, 0.0
        target = min(max(self.lim[i], 0.03), max(0.02, math.sqrt(2 * self.acc * left)), 1.5 * left + 0.015)
        self.v = min(target, self.v + self.acc * dt)
        v = self.v * p.dir
        k1, k2 = self.gain
        if self.calm():
            k1, k2 = k1 * self.B_GAIN ** 2, k2 * self.B_GAIN
        om = v * p.k[i] - k1 * v * self.e - k2 * abs(v) * math.sin(self.psi)
        lim = (self.B_OM if self.calm() else 1.1) * abs(v) + 0.01
        om = max(-lim, min(lim, om))
        u = L_EFF * om + v * math.tan(self.delta)                   # sideways speed of the pin in the dolly frame
        vpx = v * math.cos(phi) - u * math.sin(phi)
        vpy = v * math.sin(phi) + u * math.cos(phi)
        off = hitch_offset(p.k[i]) if p.dir > 0 else 0.0
        w = om + 1.5 * wrap(phi + off - th)
        w = max(-0.5, min(0.5, w))
        vx, vy = vpx + PIN_X * w * math.sin(th), vpy - PIN_X * w * math.cos(th)
        c, s = math.cos(th), math.sin(th)
        return c * vx + s * vy, -s * vx + c * vy, w


class PushBack:
    """Push the dolly straight back to `target` (x, y, phi of the dolly centre) with a check at a gate.

    When the direction of travel reverses, the free casters turn over and can leave the dolly running a few
    degrees askew.  Nothing on the dolly can correct that, so it is checked before the narrow part: at `gate`
    metres before the end the dolly has to be within `room` (sideways error of its corners).  If not, the
    TriOrb pulls it forward along the line and tries again.
    """

    CREEP = (0.0, 0.0)       # m/s, m: optional slow start after a change of direction (not needed with the rear casters held)
    REPEAT = 3.0             # m: length of a new attempt before the gate

    def __init__(self, start, target, gate, room, corner, v_max, max_tries=6):
        self.target, self.gate, self.room, self.corner, self.v_max = target, gate, room, corner, v_max
        self.start, self.max_tries = start, max_tries
        self.tries, self.gates, self.done, self.failed, self.passed = 1, [], False, False, False
        self.wait = 0.0
        self._back(plan_back(start, target))

    def _back(self, path):
        self.f = Follower(path, self.v_max, creep=self.CREEP)

    @property
    def max_e(self):
        return self.f.max_e

    @property
    def max_psi(self):
        return self.f.max_psi

    def error(self, robot, hitch):
        """remaining distance, sideways error of the centre, yaw error"""
        x, y, th = robot
        phi = th + hitch
        cx = x + PIN_X * math.cos(th) - LT * math.cos(phi)
        cy = y + PIN_X * math.sin(th) - LT * math.sin(phi)
        tx, ty, tp = self.target
        c, s = math.cos(tp), math.sin(tp)
        return (cx - tx) * c + (cy - ty) * s, -(cx - tx) * s + (cy - ty) * c, wrap(phi - tp)

    def step(self, robot, hitch, dt):
        if self.done:
            return 0.0, 0.0, 0.0
        if self.wait > 0:
            self.wait -= dt
            return 0.0, 0.0, 0.0
        left, e, psi = self.error(robot, hitch)
        if self.f.p.dir < 0 and not self.passed and left <= self.gate:
            dev = abs(e) + self.corner * math.sin(abs(psi))
            self.gates.append((round(float(1000 * e), 1), round(float(math.degrees(psi)), 2), round(float(1000 * dev), 1)))
            if dev <= self.room:
                self.passed = True
            elif self.tries >= self.max_tries:
                self.done = self.failed = True
                return 0.0, 0.0, 0.0
            else:
                tx, ty, tp = self.target
                c, s = math.cos(tp), math.sin(tp)
                far = min(self.gate + self.REPEAT, (self.start[0] - tx) * c + (self.start[1] - ty) * s)
                p = Path(+1)
                n = max(2, int((far - left) / DS))
                for i in range(n + 1):
                    r = left + (far - left) * i / n - (L_EFF - LT)
                    p.add(tx + r * c, ty + r * s, tp, 0.0)
                self.f, self.wait = Follower(p, 0.30, creep=self.CREEP), 0.5
                return 0.0, 0.0, 0.0
        cmd = self.f.step(robot, hitch, dt)
        if self.f.done:
            if self.f.p.dir > 0:
                self.tries += 1
                self._back(plan_back((self.target[0] + left * math.cos(self.target[2]), self.target[1] + left * math.sin(self.target[2]), self.target[2]), self.target))
                self.wait = 0.5
            else:
                self.done = True
        return cmd
