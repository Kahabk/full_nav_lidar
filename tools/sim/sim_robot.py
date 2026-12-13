"""Simulated robot in the saved map, to test tools/go.py without the real robot.
Started by sim/run.sh (own ROS domain, never reaches the real robot). Uses the real motor
bridge's maths (robot_nav.serial_bridge), lidar noise and delays, and counts every touch
of the 38 x 65 cm body with a wall. Writes what really happened to $SIM_OUT."""
import json, math, os, random, sys, time
from collections import deque
from pathlib import Path

import cv2, numpy as np, rclpy, yaml
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

assert os.environ.get("ROS_DOMAIN_ID", "") in map(str, range(70, 80)), "only runs in the simulation domain (use run.sh)"
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src" / "robot_nav"))
sys.modules.setdefault("serial", type(sys)("serial"))      # no serial port is ever opened
from robot_nav.serial_bridge import lift, ramp, twist_to_wheels  # noqa: E402

CFG = yaml.safe_load((ROOT / "src/robot_nav/config/robot.yaml").read_text())
TRACK, VMAX = CFG["/**"]["ros__parameters"]["track_width"], CFG["/**"]["ros__parameters"]["max_wheel_speed"]
B = CFG["serial_bridge"]["ros__parameters"]
HL, HW = 0.1905, 0.324
F = 0.01                                                   # world cell, m


def world():
    """Walls as 1 cm lines through the middle of the map's wall cells (the map's 5 cm cells
    make doors look ~5 cm narrower than the lidar measures)."""
    m = yaml.safe_load((ROOT / "maps/home.yaml").read_text())
    img = cv2.imread(str(ROOT / "maps" / m["image"]), 0)
    H, W = img.shape; k = round(m["resolution"] / F)
    w = np.zeros((H * k, W * k), np.uint8)
    occ = img < 100
    for r, c in zip(*np.nonzero(occ)):
        p = (c * k + k // 2, r * k + k // 2)
        w[p[1], p[0]] = 1
        for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
            rr, cc = r + dr, c + dc
            if rr < H and 0 <= cc < W and occ[rr, cc]:
                cv2.line(w, p, (cc * k + k // 2, rr * k + k // 2), 1, 1)
    # the lidar measured room_3's doorway 0.69-0.70 m, the map's cells give 0.65:
    # shift the two door posts apart by 2.5 cm each
    ox, oy = m["origin"][:2]
    s = float(os.environ.get("SIM_ROOM3_SHIFT", "0.025"))
    def box(x0, x1, y0, y1): return (int((y0 * -1 + oy) / F) + H * k, int((y1 * -1 + oy) / F) + H * k,
                                     int((x0 - ox) / F), int((x1 - ox) / F))
    for (x0, x1, y0, y1), d in (((-2.75, -1.45, 1.97, 2.42), s), ((-1.85, -1.45, 1.38, 1.60), -s)):
        a, b, c0, c1 = box(x0, x1, y0, y1); r0, r1 = min(a, b), max(a, b); n = round(abs(d) / F)
        part = w[r0:r1, c0:c1].copy(); w[r0:r1, c0:c1] = 0
        q = -n if d > 0 else n
        w[r0 + q:r1 + q, c0:c1] |= part
    # room_2's doorway is 0.63 m on the map (robot 0.648 m), its real width is NOT measured:
    # assume it is 4 cm wider, like the other doors (SIM_ROOM2_SHIFT=0 = as on the map)
    n = round(float(os.environ.get("SIM_ROOM2_SHIFT", "0.04")) / F)
    if n:
        a, b, c0, c1 = box(1.40, 2.40, 4.22, 4.85); r0, r1 = min(a, b), max(a, b)
        part = w[r0:r1, c0:c1].copy(); w[r0:r1, c0:c1] = 0
        w[r0:r1, c0 + n:c1 + n] |= part
    return w, cv2.distanceTransform(1 - w, cv2.DIST_L2, 5) * F, ox, oy


class Sim(Node):
    def __init__(self):
        super().__init__("sim_robot")
        self.rng = random.Random(int(os.environ.get("SIM_SEED", "1")))
        self.np = np.random.default_rng(int(os.environ.get("SIM_SEED", "1")))
        self.w, self.df, self.ox, self.oy = world()
        self.x, self.y, self.a = [float(v) for v in os.environ.get("SIM_START", "0.068,0.058,0.057").split(",")]
        self.od = [0.0, 0.0, 0.0]                          # lidar odometry (drifts a little)
        self.cur, self.target, self.last_cmd, self.ws = [0.0, 0.0], (0.0, 0.0), -9.0, [0.0, 0.0]
        self.gain = [self.rng.uniform(0.96, 1.04) for _ in range(2)]
        self.hist = deque(maxlen=60); self.touch = 0; self.touch_at = []; self.dist = 0.0
        self.turned = 0.0; self.rev = 0.0; self.trail = []
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.p_scan = self.create_publisher(LaserScan, "scan", qos_profile_sensor_data)
        self.p_odom = self.create_publisher(Odometry, "odom_rf2o", 10)
        self.tf = TransformBroadcaster(self); self.stf = StaticTransformBroadcaster(self)
        t = TransformStamped(); t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = "base_link", "laser"
        t.transform.translation.z = 0.1; t.transform.rotation.z = 1.0; t.transform.rotation.w = 0.0
        self.stf.sendTransform(t)
        yy, xx = np.meshgrid(np.linspace(-HW, HW, 33), np.linspace(-HL, HL, 20))
        e = (np.abs(np.abs(yy) - HW) < 1e-6) | (np.abs(np.abs(xx) - HL) < 1e-6)
        self.edge = np.c_[xx[e], yy[e]]
        self.last = time.monotonic(); self.t0 = self.last
        self.create_timer(0.01, self.step); self.create_timer(0.1, self.sense); self.create_timer(1.0, self.save)

    def on_cmd(self, m):
        self.target = twist_to_wheels(m.linear.x, m.angular.z, TRACK, VMAX); self.last_cmd = time.monotonic()

    def look(self, x, y, f):
        r = (self.df.shape[0] - (y - self.oy) / F).astype(int); c = ((x - self.ox) / F).astype(int)
        ok = (r >= 0) & (r < f.shape[0]) & (c >= 0) & (c < f.shape[1])
        out = np.full(len(x), 9.0); out[ok] = f[r[ok], c[ok]]; return out

    def gap(self, x, y, a):
        c, s = math.cos(a), math.sin(a); e = self.edge
        return float(self.look(x + c * e[:, 0] - s * e[:, 1], y + s * e[:, 0] + c * e[:, 1], self.df).min())

    def step(self):
        now = time.monotonic(); dt = min(now - self.last, 0.05); self.last = now
        if now - self.last_cmd > B["cmd_timeout"]:
            self.target = (0.0, 0.0); self.cur = [0.0, 0.0]
        for i in (0, 1):
            self.cur[i] = ramp(self.cur[i], self.target[i], dt, B["accel"], B["decel"])
        spin = self.cur[0] * self.cur[1] < 0 and min(map(abs, self.cur)) >= 0.02
        for i, fm in enumerate((B["floor_min_left"], B["floor_min_right"])):
            f = lift(self.cur[i], B["floor_min_spin"] if spin else fm)
            frac = 0.0 if f == 0 else (abs(f) - (B["floor_min_spin"] if spin else fm)) / (1 - (B["floor_min_spin"] if spin else fm))
            base, top = (0.05, 1.0) if spin else (0.30, 0.85)   # fitted to the speeds in log/go.txt
            v = 0.0 if f == 0 else math.copysign(VMAX * (base + (top - base) * frac), f) * self.gain[i]
            self.ws[i] += (v - self.ws[i]) * min(1.0, dt / 0.08)
        v, w = (self.ws[0] + self.ws[1]) / 2, (self.ws[1] - self.ws[0]) / TRACK
        w += self.np.normal(0, 0.05) * (abs(v) > 0.02)
        nx, ny, na = self.x + v * dt * math.cos(self.a), self.y + v * dt * math.sin(self.a), self.a + w * dt
        if self.gap(nx, ny, na) < 0.008 and self.gap(nx, ny, na) <= self.gap(self.x, self.y, self.a):
            if not self.touch_at or now - self.touch_at[-1][0] > 1.0:
                self.touch += 1; print(f"TOUCH at {self.x:.2f} {self.y:.2f} {math.degrees(self.a):.0f}", flush=True)
                self.touch_at.append([now, round(self.x, 2), round(self.y, 2)])
            self.touch_at[-1][0] = now; v = w = 0.0; nx, ny, na = self.x, self.y, self.a
        self.dist += abs(v) * dt; self.turned += abs(w) * dt; self.rev += max(0, -v) * dt
        self.x, self.y, self.a = nx, ny, na
        c, s = math.cos(self.od[2]), math.sin(self.od[2])
        self.od[0] += v * dt * c; self.od[1] += v * dt * s; self.od[2] += w * dt * 1.01
        self.hist.append((now, self.x, self.y, self.a, *self.od, self.get_clock().now().to_msg()))

    def sense(self):
        if len(self.hist) < 12: return
        now = time.monotonic(); h = min(self.hist, key=lambda q: abs(q[0] - (now - 0.07))); _, x, y, a, ox, oy, oa, st = h
        N = 720; ang = -math.pi + np.arange(N) * 2 * math.pi / N
        dx, dy = np.cos(ang + a + math.pi), np.sin(ang + a + math.pi); r = np.full(N, 0.03); live = np.ones(N, bool)
        for _ in range(80):
            d = self.look(x + r * dx, y + r * dy, self.df); r[live] += np.maximum(d[live] * 0.95, 0.004)
            live &= (d > 0.008) & (r < 12);
            if not live.any(): break
        r = np.where(r < 12, r + self.np.normal(0, 0.008, N), np.inf); r[self.np.random(N) < 0.02] = np.inf
        m = LaserScan(); m.header.stamp, m.header.frame_id = st, "laser"
        m.angle_min, m.angle_max, m.angle_increment = -math.pi, math.pi - 2 * math.pi / N, 2 * math.pi / N
        m.range_min, m.range_max, m.scan_time = 0.05, 12.0, 0.1; m.ranges = r.astype(float).tolist()
        n = self.np.normal(0, 1, 3); ox, oy, oa = ox + n[0] * .003, oy + n[1] * .003, oa + n[2] * .003
        o = Odometry(); o.header.stamp, o.header.frame_id, o.child_frame_id = st, "odom", "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y = ox, oy
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(oa / 2), math.cos(oa / 2)
        t = TransformStamped(); t.header = o.header; t.child_frame_id = "base_link"
        t.transform.translation.x, t.transform.translation.y = ox, oy; t.transform.rotation = o.pose.pose.orientation
        self.tf.sendTransform(t); self.p_odom.publish(o); self.p_scan.publish(m)

    def save(self):
        self.trail.append([round(self.x, 3), round(self.y, 3), round(self.a, 3)])
        Path(os.environ["SIM_OUT"]).write_text(json.dumps(dict(pose=self.trail[-1], touches=self.touch,
            touch_at=[t[1:] for t in self.touch_at], drove=round(self.dist, 2), reversed=round(self.rev, 2),
            turned_deg=round(math.degrees(self.turned)), trail=self.trail)))


rclpy.init(); n = Sim()
try: rclpy.spin(n)
except KeyboardInterrupt: pass
