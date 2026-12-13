"""Drive through a narrow door: follow the planned route through it, kept exactly in the
middle by the live lidar (Nav2 can't: the robot is 65 cm wide and the doors ~68-80 cm).
    python3 tools/pass_door.py --path "x,y;x,y;..." --narrow K   (go.py does this)
    python3 tools/pass_door.py [distance_m] [--axis RAD]          straight through, by hand
    python3 tools/pass_door.py --look [--axis RAD]                only print what it sees
--path: the route through the door in the MAP frame (from the planner, so it already bends
for diagonal or L-shaped doorways); --narrow: index of its narrowest point.
--axis: door direction in the MAP frame for the by-hand use. Everything is also written to
log/pass_door.txt.

Seeing the door: around the route's direction (+-16 deg) it tries every 2 deg and measures
in the live scan the free width of the strip the body would sweep. The widest strip is the
way through: its width is the real door width (whatever the robot's angle), its middle line
is where the body must be.

Driving:
  FOLLOW   follow the route (aim 0.45 m ahead on it). Where the lidar sees it narrow
           (< 1 m), steer to the lidar's middle line instead of the map's route.
  ALIGN    once, ~0.5 m before the narrowest point, stopped: turn (short pulses) to point
           at the middle of the door, creep to ~12 cm before the jambs, turn to point
           through. If the body is too far off the middle, back up 0.35 m and do it again.
  The route's end reached -> THROUGH. Steering never swings a corner into something close
  beside it; turning on the spot only where the corners have room.
Stops if anything is in the way of the motion (2 scans in a row, the lidar is +-3 cm), the
door is narrower than the robot, or the camera (if running) sees something low ahead.
After a stop it backs out to where it started, so go.py can try again. Ctrl+C stops it."""
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener

HALF_LEN, HALF_W = 0.19, 0.324      # robot body (nav2_params.yaml footprint)
ROBOT_W = 2 * HALF_W
LASER_YAW = math.pi                 # lidar mounted backwards (launch arg lidar_yaw)
MARGIN = 0.01                       # stop if anything is closer than this to the body
SPEED = 0.12                        # m/s asked (the bridge makes it ~0.25 real)
CREEP = 0.10                        # m/s asked near the door
AHEAD = 0.45                        # m: aim this far ahead on the route
NARROW = 1.0                        # m: narrower than this -> steer by the lidar's middle line
REACH = 1.2                         # m: the strip checked ahead
SPAN = 16                           # deg: search this far either side of the route's direction
ALIGN_AT = 0.50                     # m: stop and align when the narrowest point is this close
FRONT_GAP = 0.12                    # m: creep up to this far before the jambs
AIM_DEG = 3.0                       # deg: pointing good enough
CAM_AHEAD = 0.85                    # camera: stop for low things on the floor closer than this
CAM_HALF = 0.25                     # ...in the middle of the path (door jambs are wider)
CAM_POINTS = 4                      # ...seen by at least this many image columns
LOG = Path(__file__).resolve().parent.parent / "log" / "pass_door.txt"


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def passage(x, y, axis):
    """The way through near direction `axis` (robot frame, rad).
    -> dict(width, t, off, jamb): t = direction of the strip, off = how far left of the
    robot centre the strip's middle line is, jamb = how far ahead (along t) the narrowest
    point is."""
    best = None
    for deg in range(-SPAN, SPAN + 1, 2):
        t = axis + math.radians(deg)
        u = x * math.cos(t) + y * math.sin(t)          # along the direction
        v = -x * math.sin(t) + y * math.cos(t)         # left of it
        m = (u > -HALF_LEN) & (u < REACH) & (np.abs(v) < 0.9)
        lm, rm = m & (v > 0), m & (v < 0)
        left = float(v[lm].min(initial=0.9))
        right = float(-v[rm].max(initial=-0.9))
        score = left + right - 0.002 * abs(deg)        # widest, then closest to the route
        if best is None or score > best[0]:
            ul = float(u[lm][np.argmin(v[lm])]) if lm.any() else REACH
            ur = float(u[rm][np.argmax(v[rm])]) if rm.any() else REACH
            best = (score, dict(width=left + right, t=t, off=(left - right) / 2,
                                jamb=min(ul, ur), left=left, right=right))
    return best[1]


def aim_at(p, ahead):
    """Direction (robot frame) to the point `ahead` m along the strip's middle line."""
    t, off = p["t"], p["off"]
    return math.atan2(ahead * math.sin(t) + off * math.cos(t),
                      ahead * math.cos(t) - off * math.sin(t))


def parse_path(text):
    return np.array([[float(v) for v in pt.split(",")] for pt in text.split(";") if pt.strip()])


def main():
    args = sys.argv[1:]

    def opt(name, conv, default=None):
        return conv(args[args.index(name) + 1]) if name in args else default

    axis_map = opt("--axis", float)
    route_map = opt("--path", parse_path)
    narrow_i = opt("--narrow", int)
    if narrow_i is not None and narrow_i < 0:
        narrow_i = None                                      # already past the narrowest point
    nums = [a for i, a in enumerate(args)
            if not a.startswith("-") and (i == 0 or not args[i - 1].startswith("--"))]
    dist = float(nums[0]) if nums else 1.6
    LOG.parent.mkdir(exist_ok=True)
    logf = open(LOG, "a")

    def say(msg, end="\n"):
        print(msg, end=end, flush=True)
        if end == "\n":
            logf.write(f"{time.strftime('%H:%M:%S')} {msg.strip()}\n")
            logf.flush()

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = rclpy.create_node("pass_door")
    tfb = Buffer()
    TransformListener(tfb, node)
    got = {}
    node.create_subscription(LaserScan, "scan", lambda m: got.__setitem__("scan", m),
                             qos_profile_sensor_data)
    node.create_subscription(Odometry, "odom_rf2o", lambda m: got.__setitem__(
        "odom", (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))), 10)
    node.create_subscription(PointCloud2, "camera_safety/obstacles", lambda m: got.__setitem__(
        "cam", (time.monotonic(), np.array([[q[0], q[1]] for q in point_cloud2.read_points(
            m, ("x", "y"), skip_nans=True)]).reshape(-1, 2))), 2)
    pub = node.create_publisher(Twist, "cmd_vel", 10)

    def send(v, w):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        pub.publish(msg)

    def stop():
        for _ in range(5):
            send(0.0, 0.0)
            time.sleep(0.05)

    def spin(sec=0.05):
        rclpy.spin_once(node, timeout_sec=sec)

    def points():
        s = got["scan"]
        r = np.array(s.ranges)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment + LASER_YAW
        ok = np.isfinite(r) & (r > 0.05)
        return r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])          # x ahead, y left

    def fresh_points(wait=0.25):
        """A scan taken after the robot stopped moving."""
        end = time.monotonic() + wait
        while time.monotonic() < end:
            spin()
        return points()

    def moved_from(p0):
        return math.hypot(got["odom"][0] - p0[0], got["odom"][1] - p0[1])

    end = time.monotonic() + 5
    while ("scan" not in got or "odom" not in got) and time.monotonic() < end:
        spin(0.1)
    if "scan" not in got or "odom" not in got:
        raise SystemExit("no /scan or /odom_rf2o: is navigation running?")

    # where the robot is on the map now; afterwards follow its moves with the lidar odometry
    # (smooth, and accurate over a few metres)
    map0 = None
    if axis_map is not None or route_map is not None:
        end = time.monotonic() + 3
        while not tfb.can_transform("map", "base_link", Time()) and time.monotonic() < end:
            spin(0.1)
        try:
            t = tfb.lookup_transform("map", "base_link", Time()).transform
            map0 = (t.translation.x, t.translation.y, yaw_of(t.rotation))
        except Exception as e:
            say(f"no map pose ({e.__class__.__name__}): going straight ahead")
    start = got["odom"]

    def pose_map():
        """Robot pose in the map = map pose at the start + odometry since then."""
        ox, oy, oyaw = got["odom"]
        dx, dy = ox - start[0], oy - start[1]
        c, s = math.cos(-start[2]), math.sin(-start[2])
        lx, ly = c * dx - s * dy, s * dx + c * dy          # move in the start's own frame
        if map0 is None:
            return lx, ly, wrap(oyaw - start[2])
        c, s = math.cos(map0[2]), math.sin(map0[2])
        return map0[0] + c * lx - s * ly, map0[1] + s * lx + c * ly, wrap(map0[2] + oyaw - start[2])

    # the route, in the map frame
    if route_map is None or map0 is None:                    # by hand: a straight line
        px, py, pyaw = pose_map()
        heading = axis_map if (axis_map is not None and map0 is not None) else pyaw
        route_map = np.array([[px + d * math.cos(heading), py + d * math.sin(heading)]
                              for d in np.arange(0, dist + 0.001, 0.05)])
        narrow_i = None
    seg = np.hypot(*np.diff(route_map, axis=0).T)
    along = np.r_[0, np.cumsum(seg)]                         # distance along the route

    def route_robot():
        """The route in the robot's frame."""
        rx, ry, ryaw = pose_map()
        d = route_map - [rx, ry]
        c, s = math.cos(-ryaw), math.sin(-ryaw)
        return np.c_[c * d[:, 0] - s * d[:, 1], s * d[:, 0] + c * d[:, 1]]

    state = dict(i=0)

    def on_route():
        """-> (index of the nearest route point ahead, route in robot frame)."""
        R = route_robot()
        lo, hi = state["i"], min(len(R), state["i"] + 40)   # only forwards: never back
        k = lo + int(np.argmin(np.hypot(R[lo:hi, 0], R[lo:hi, 1])))
        state["i"] = k
        return k, R

    def route_dir(R, k, span=0.3):
        """Direction of the route at index k (robot frame)."""
        j = int(np.searchsorted(along, along[k] + span))
        j = min(max(j, k + 1), len(R) - 1)
        i = max(0, k - 1) if j == k else k
        return math.atan2(R[j, 1] - R[i, 1], R[j, 0] - R[i, 0])

    def bearing_ahead():
        """Direction (robot frame) to the route point AHEAD m further on."""
        k, R = on_route()
        j = min(len(R) - 1, int(np.searchsorted(along, along[k] + AHEAD)))
        return math.atan2(R[j, 1], R[j, 0])

    def allowed_off(width):
        return max(0.005, (width - ROBOT_W) / 2 - 0.01)

    if "--look" in args:
        x, y = points()
        k, R = on_route()
        p = passage(x, y, route_dir(R, k))
        say(f"way through: {p['width']:.2f} m wide (robot {ROBOT_W:.2f} m: "
            f"{(p['width'] - ROBOT_W) / 2 * 100:.1f} cm each side), direction "
            f"{math.degrees(p['t']):+.0f} deg, middle line {p['off'] * 100:+.0f} cm left, "
            f"narrowest {p['jamb']:.2f} m ahead")
        node.destroy_node()
        rclpy.try_shutdown()
        return

    # ---- safety -----------------------------------------------------------------------
    seen = dict(n=0)

    def danger(x, y, v=1, confirm=True):
        """Reason to stop now, or None. v = +1 forward, -1 reverse.
        Only things in the way of the motion count: for forward, the front half of the
        body outline and just ahead of it (things beside or behind don't block driving
        forward away from them). Needs 2 scans in a row (lidar noise is +-3 cm)."""
        if v > 0:
            hit = (x > 0) & (x < HALF_LEN + 0.06) & (np.abs(y) < HALF_W + MARGIN) & \
                ((x >= HALF_LEN - 0.01) | (np.abs(y) < HALF_W - 0.01))
        else:
            hit = (x < 0) & (x > -HALF_LEN - 0.06) & (np.abs(y) < HALF_W + MARGIN) & \
                ((x <= -HALF_LEN + 0.01) | (np.abs(y) < HALF_W - 0.01))
        why = None
        if hit.any():
            k = np.argmax(hit)
            why = f"something {x[k]:+.2f} m ahead, {y[k]:+.2f} m left is in the way"
        elif v > 0 and "cam" in got and time.monotonic() - got["cam"][0] < 0.5:
            c = got["cam"][1]
            low = (c[:, 0] < CAM_AHEAD) & (np.abs(c[:, 1]) < CAM_HALF)
            if low.sum() >= CAM_POINTS:
                why = f"the camera sees something low {c[low, 0].min():.2f} m ahead"
        if why is None:
            seen["n"] = 0
            return None
        seen["n"] += 1
        return why if (seen["n"] >= 2 or not confirm) else None

    def turn_blocked(x, y):
        """Points a corner would sweep through when turning on the spot."""
        r = np.hypot(x, y)
        outside = (np.abs(x) > HALF_LEN) | (np.abs(y) > HALF_W)
        return outside & (r < math.hypot(HALF_LEN, HALF_W) + 0.015)

    def safe_w(x, y, w):
        """Limit steering so no corner swings into something close beside it.
        Driving forward and turning left swings the front-left corner left and the rear
        corners right; turning right the opposite."""
        near = (np.abs(y) > HALF_W - 0.03) & (np.abs(y) < HALF_W + 0.04) & (np.abs(x) < HALF_LEN + 0.04)
        front, rear, left, right = x > 0, x <= 0, y > 0, y < 0
        no_left = (near & front & left).any() or (near & rear & right).any()
        no_right = (near & front & right).any() or (near & rear & left).any()
        if no_left and w > 0:
            w = 0.0
        if no_right and w < 0:
            w = 0.0
        return w

    def creep(dist_m, v):
        """Straight forward/back, stops early if something is in the way."""
        p0 = got["odom"]
        while moved_from(p0) < dist_m:
            spin()
            x, y = points()
            if danger(x, y, 1 if v > 0 else -1):
                break
            send(v, 0.0)
            time.sleep(0.05)
        stop()

    def make_room_to_turn():
        """Shift up to 4 x 5 cm forward or back (where there is more room) so the corners clear."""
        for _ in range(4):
            x, y = fresh_points()
            if not turn_blocked(x, y).any():
                return True
            fwd = float(np.min(x[(x > HALF_LEN) & (np.abs(y) < HALF_W + 0.02)] - HALF_LEN, initial=1.0))
            back = float(np.min(-x[(x < -HALF_LEN) & (np.abs(y) < HALF_W + 0.02)] - HALF_LEN, initial=1.0))
            if max(fwd, back) < 0.03:
                return False
            creep(0.05, CREEP if fwd >= back else -CREEP)
        return not turn_blocked(*fresh_points()).any()

    def turn_to(err_fn, tol_deg=AIM_DEG, max_s=20):
        """Pulse-turn until err_fn(x, y) (rad, + = turn left) is within tol. -> True if done."""
        end = time.monotonic() + max_s
        while time.monotonic() < end:
            x, y = fresh_points()
            err = err_fn(x, y)
            if abs(math.degrees(err)) <= tol_deg:
                return True
            if turn_blocked(x, y).any() and not make_room_to_turn():
                say("no room to turn here: going on as it is")
                return False
            # longer pulse for big errors, short for fine ones (the bridge ramps up)
            pulse = 0.14 if abs(err) > 0.25 else 0.09 if abs(err) > 0.08 else 0.06
            send(0.0, 0.6 if err > 0 else -0.6)
            time.sleep(pulse)
            send(0.0, 0.0)
            time.sleep(0.3)
        return False

    # ---- drive --------------------------------------------------------------------------
    result, aligned, aligns = "?", narrow_i is None, 0
    width_seen = []
    say(f"--- door crossing: route {along[-1]:.2f} m"
        + (f", narrowest {along[narrow_i]:.2f} m along it" if narrow_i is not None else ""))
    try:
        # facing far off the route? turn towards it first
        if abs(bearing_ahead()) > 0.6:
            turn_to(lambda x, y: bearing_ahead(), tol_deg=15)
        while True:
            spin()
            x, y = points()
            k, R = on_route()
            if along[-1] - along[k] < 0.08:
                result = f"THROUGH: followed the route {along[-1]:.2f} m"
                break
            why = danger(x, y, 1)
            if why:
                result = f"STOPPED: {why}"
                break
            here_dir = route_dir(R, k)
            p = passage(x, y, here_dir)

            # stop and line up before the narrowest point (once)
            if not aligned and along[narrow_i] - along[k] <= ALIGN_AT + HALF_LEN:
                stop()
                aligns += 1
                door_dir = route_dir(R, narrow_i, span=0.25)
                x, y = fresh_points()
                p = passage(x, y, door_dir)
                width_seen.append(p["width"])
                if p["width"] < ROBOT_W + MARGIN:
                    result = f"STOPPED: the door is only {p['width']:.2f} m wide"
                    break
                say(f"\nALIGN {aligns}: door {p['width']:.2f} m wide -> {allowed_off(p['width']) * 100:.1f} cm "
                    f"off the middle allowed; now {p['off'] * 100:+.1f} cm, angle "
                    f"{math.degrees(p['t']):+.1f} deg, jambs {p['jamb'] - HALF_LEN:.2f} m ahead")

                def door_now(x, y):
                    kk, RR = on_route()
                    return passage(x, y, route_dir(RR, narrow_i, span=0.25))
                # a) point at the middle of the door
                turn_to(lambda x, y: aim_at(door_now(x, y), max(door_now(x, y)["jamb"], 0.3)))
                # b) creep straight up to just before the jambs
                x, y = fresh_points()
                creep(max(0.0, door_now(x, y)["jamb"] - HALF_LEN - FRONT_GAP), CREEP)
                # c) point straight through
                turn_to(lambda x, y: door_now(x, y)["t"])
                x, y = fresh_points()
                p = door_now(x, y)
                tol = allowed_off(p["width"])
                say(f"ALIGN {aligns} done: {p['off'] * 100:+.1f} cm off the middle (allowed "
                    f"{tol * 100:.1f}), angle {math.degrees(p['t']):+.1f} deg")
                if abs(p["off"]) <= tol + 0.005 or aligns >= 3:
                    aligned = True
                else:
                    say("too far off the middle: backing up 0.35 m to line up again")
                    creep(0.35, -CREEP)
                    state["i"] = max(0, state["i"] - 10)
                continue

            # follow the route; where it is narrow, the lidar's middle line is the truth
            j = min(len(R) - 1, int(np.searchsorted(along, along[k] + AHEAD)))
            tx, ty = R[j]
            narrow_here = p["width"] < NARROW and p["jamb"] > -HALF_LEN
            if narrow_here:
                # lidar middle line, AHEAD m along the strip direction
                bearing = aim_at(p, AHEAD)
            else:
                bearing = math.atan2(ty, tx)
            limit = 0.3 if narrow_here else 0.6
            w = safe_w(x, y, max(-limit, min(limit, 1.5 * bearing)))
            send(CREEP if narrow_here else SPEED, w)
            say(f"\r{along[k]:4.2f}/{along[-1]:.2f} m  {'DOOR' if narrow_here else 'route'}  "
                f"way {p['width']:.2f} m  middle {p['off'] * 100:+.0f} cm  "
                f"steer {math.degrees(bearing):+3.0f} deg   ", end="")
            time.sleep(0.05)
    except KeyboardInterrupt:
        result = "Ctrl+C"
    stop()
    say(f"\n{result}")
    if width_seen:
        say(f"door measured {np.median(width_seen):.2f} m wide by the lidar "
            f"({(np.median(width_seen) - ROBOT_W) / 2 * 100:.1f} cm each side)")
    if result.startswith("STOPPED"):                       # back out so go.py can try again
        say("backing out the way it came...")
        back = min(moved_from(start), 0.8)
        creep(back, -CREEP)
    logf.close()
    node.destroy_node()
    rclpy.try_shutdown()
    raise SystemExit(0 if result.startswith("THROUGH") else 1)


if __name__ == "__main__":
    main()
