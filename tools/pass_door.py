"""Drive through a narrow door along its middle line, steering with the live lidar
(Nav2 can't: the robot is 65 cm wide and the doors are ~68-83 cm).
    python3 tools/pass_door.py --line X,Y,DEG --end D       (go.py does this)
    python3 tools/pass_door.py --line X,Y,DEG --end D --look   only measure, no driving
    python3 tools/pass_door.py --free     no door: just get to a place with room to turn
X,Y = middle of the door and DEG = direction through it, on the map. D = how far past the
middle of the door to stop. Everything is also written to log/pass_door.txt.

One idea: there is ONE straight line through the door, and the robot stays on it.
  Where is the line?  The map gives it roughly, the live lidar corrects it on every scan
                      (widest free strip between the two door posts).
  GET ON IT   Standing beside the line and facing across it (e.g. just out of another door):
              drive straight until the line is under the robot. Then turn along it.
  DRIVE       Always steering back to the line, so a wide door is passed without stopping.
  CHECK       Just before the door posts: on the line and straight enough for THIS door? If
              not, reverse ~0.4 m, also steering to the line, and come again (max 4 times).
  TIGHT       No room to turn before or behind the door (room_1)? tools/tight.py plans a few
              short moves with the real body size and the live lidar.
Stops only if something is really in the way in front (2 scans in a row)."""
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

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tight  # noqa: E402

HALF_LEN, HALF_W = 0.19, 0.324      # robot body (nav2_params.yaml footprint)
CORNER = math.hypot(HALF_LEN, HALF_W)
LASER_YAW = math.pi                 # lidar mounted backwards (launch arg lidar_yaw)
FAST, SLOW = 0.16, 0.10             # m/s asked: before/after the door, between the posts
LOOK = 0.35                         # m: steer to the line this far ahead
GATE = 0.10                         # m: check the line-up this far before the posts
CAM_AHEAD, CAM_HALF, CAM_POINTS = 0.85, 0.25, 4   # camera: low things in the middle ahead
LOG = Path(__file__).resolve().parent.parent / "log" / "pass_door.txt"


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clip(v, lim):
    return max(-lim, min(lim, v))


def measure(x, y, c, t0):
    """Door posts in the scan. x, y = lidar points, c = middle of the door and t0 = its
    direction, all in the robot frame, roughly known. -> (width, direction, sideways
    correction of c) or None if the two posts are not both seen."""
    res = []
    for deg in np.arange(-10, 10.1, 1.0):
        t = t0 + math.radians(deg)
        u = (x - c[0]) * math.cos(t) + (y - c[1]) * math.sin(t)
        v = -(x - c[0]) * math.sin(t) + (y - c[1]) * math.cos(t)
        m = (np.abs(u) < 0.45) & (np.abs(v) < 0.65)
        lv, rv = v[m & (v > 0)], -v[m & (v <= 0)]
        if len(lv) < 3 or len(rv) < 3:
            continue
        # 2nd nearest point: one stray lidar point must not move the line
        left, right = float(np.partition(lv, 1)[1]), float(np.partition(rv, 1)[1])
        res.append((left + right, t, (left - right) / 2))
    if not res:
        return None
    w = max(r[0] for r in res)
    if not 0.60 < w < 1.15:
        return None
    top = [r for r in res if r[0] > w - 0.006]             # the top is flat: take its middle
    return w, float(np.mean([r[1] for r in top])), float(np.mean([r[2] for r in top]))


def main():
    args = sys.argv[1:]
    free = "--free" in args
    lx, ly, ldeg = (0, 0, 0) if free else (float(v) for v in args[args.index("--line") + 1].split(","))
    s_end = float(args[args.index("--end") + 1]) if "--end" in args else 0.6
    LOG.parent.mkdir(exist_ok=True)
    logf = open(LOG, "a")

    def say(msg):
        print(msg, flush=True)
        logf.write(f"{time.strftime('%H:%M:%S')} {msg}\n")
        logf.flush()

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = rclpy.create_node("pass_door")
    tfb = Buffer()
    TransformListener(tfb, node)
    got = {"n": 0}

    def on_scan(m):
        got["scan"], got["n"] = m, got["n"] + 1

    node.create_subscription(LaserScan, "scan", on_scan, qos_profile_sensor_data)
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

    def wait(sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    def stop():
        for _ in range(4):
            send(0.0, 0.0)
            wait(0.04)
        wait(0.25)                                         # let it stand still, get a fresh scan

    def points():
        s = got["scan"]
        r = np.array(s.ranges)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment + LASER_YAW
        ok = np.isfinite(r) & (r > 0.05)
        return r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])          # x ahead, y left

    def finish(code):
        logf.close()
        node.destroy_node()
        rclpy.try_shutdown()
        raise SystemExit(code)

    # ---- the line, kept in the odometry frame ---------------------------------------------
    end = time.monotonic() + 8
    m = None
    while time.monotonic() < end and m is None:
        rclpy.spin_once(node, timeout_sec=0.1)
        if "scan" in got and "odom" in got:
            if free:                                       # needs no map, only the lidar
                break
            try:
                m = tfb.lookup_transform("map", "base_link", Time()).transform
            except Exception:
                pass
    if "odom" not in got or "scan" not in got or (m is None and not free):  # never drive blind
        say("STOPPED: no lidar, odometry or map position: is navigation running?")
        finish(1)
    ox, oy, oa = got["odom"]
    mx, my, ma = (0, 0, 0) if free else (m.translation.x, m.translation.y, yaw_of(m.rotation))
    r = oa - ma
    line = dict(x=ox + math.cos(r) * (lx - mx) - math.sin(r) * (ly - my),
                y=oy + math.sin(r) * (lx - mx) + math.cos(r) * (ly - my),
                a=wrap(math.radians(ldeg) + r), w=None, seen=0, n=0)

    def where():
        """Robot relative to the line -> (s: along it, 0 = middle of the door, e: how far
        left of it, phi: heading relative to it)."""
        x, y, a = got["odom"]
        dx, dy, c, s = x - line["x"], y - line["y"], math.cos(line["a"]), math.sin(line["a"])
        return dx * c + dy * s, -dx * s + dy * c, wrap(a - line["a"])

    def update(gain):
        """Correct the line with the newest scan (once per scan)."""
        if got["n"] == line["n"]:
            return
        line["n"] = got["n"]
        s, e, phi = where()
        if not -1.5 < s < 0.25:                            # posts not (or no longer) well seen
            return
        x, y = points()
        t = -phi
        c = (-s * math.cos(t) + e * math.sin(t), -s * math.sin(t) - e * math.cos(t))
        q = measure(x, y, c, t)
        if q is None:
            return
        w, t1, off = q
        line["w"] = w if line["w"] is None else 0.8 * line["w"] + 0.2 * w
        line["seen"] += 1
        line["x"] -= gain * off * math.sin(line["a"])
        line["y"] += gain * off * math.cos(line["a"])
        line["a"] = wrap(line["a"] + gain * wrap(t1 - t))

    def look(n=4):
        """Standing still: settle the line on a few scans."""
        for _ in range(n):
            k = got["n"]
            end = time.monotonic() + 0.5
            while got["n"] == k and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
            update(0.5)

    def spare():
        """Free room each side of the body in this door."""
        return ((line["w"] or 0.70) - 2 * HALF_W) / 2

    # ---- moving ---------------------------------------------------------------------------
    hits = dict(n=0, k=-1)

    def blocked(v):
        """Something really in the way of the body, straight ahead (or behind, v < 0)?"""
        x, y = points()
        d = x - HALF_LEN if v > 0 else -x - HALF_LEN
        hit = (d > -0.03) & (d < 0.05) & (np.abs(y) < HALF_W - 0.005)
        why = None
        if hit.sum() >= 2:
            why = (f"{'ahead' if v > 0 else 'behind'}, {abs(float(np.median(y[hit]))) * 100:.0f} cm to the "
                   f"{'left' if np.median(y[hit]) > 0 else 'right'}")
        elif v > 0 and "cam" in got and time.monotonic() - got["cam"][0] < 0.5:
            c = got["cam"][1]
            low = (c[:, 0] < CAM_AHEAD) & (np.abs(c[:, 1]) < CAM_HALF)
            if low.sum() >= CAM_POINTS:
                why = f"ahead, low on the floor (seen by the camera), {c[low, 0].min():.2f} m"
        if got["n"] != hits["k"]:
            hits["k"] = got["n"]
            hits["n"] = hits["n"] + 1 if why else 0
        return why if hits["n"] >= 2 else None

    def turn_room():
        x, y = points()
        out = (np.abs(x) > HALF_LEN) | (np.abs(y) > HALF_W)
        return float(np.min(np.hypot(x[out], y[out]), initial=9.0)) - CORNER

    def turn(target, tol, max_s=14):
        """Turn on the spot until phi = target: one smooth turn, then short pulses."""
        end = time.monotonic() + max_s
        err = wrap(target - where()[2])
        if abs(err) > math.radians(14):
            side = 1 if err > 0 else -1
            while side * err > math.radians(13) and time.monotonic() < end:
                send(0.0, side * 0.7)
                wait(0.04)
                err = wrap(target - where()[2])
            stop()
        while time.monotonic() < end:
            update(0.3)
            err = wrap(target - where()[2])
            if abs(err) <= tol:
                return True
            send(0.0, 0.6 if err > 0 else -0.6)
            wait(0.12 if abs(err) > 0.12 else 0.06)
            send(0.0, 0.0)
            wait(0.35)
        return False

    still = {}

    def stuck(start=False):
        """Motors asked to move but the robot has not moved 1.5 cm in 1.5 s: a corner is
        caught on something. Never keep pushing."""
        now, (x, y, _) = time.monotonic(), got["odom"]
        if start or math.hypot(x - still["x"], y - still["y"]) > 0.015:
            still.update(t=now, x=x, y=y)
        return now - still["t"] > 1.5

    def straight(dist):
        """Straight on (dist > 0) or back, without following the line. -> m really driven"""
        v, p0 = (SLOW if dist > 0 else -SLOW), got["odom"]
        moved = lambda: math.hypot(got["odom"][0] - p0[0], got["odom"][1] - p0[1])  # noqa: E731
        stuck(start=True)
        while moved() < abs(dist) - 0.03 and not blocked(v):
            if stuck():
                say("not moving: a corner is caught, moving off the other way")
                stop()
                end, p1 = time.monotonic() + 1.5, got["odom"]
                while time.monotonic() < end and not blocked(-v) and \
                        math.hypot(got["odom"][0] - p1[0], got["odom"][1] - p1[1]) < 0.04:
                    send(-v, 0.0)
                    wait(0.04)
                break
            send(v, 0.0)
            wait(0.04)
        stop()
        return moved()

    def follow(s_to, v):
        """Drive along the line to s_to, forward or back, always steering onto it.
        -> None, or why it stopped."""
        sign = 1 if v > 0 else -1
        why = None
        stuck(start=True)
        while sign * (s_to - where()[0]) > 0.02:
            update(0.2)
            why = blocked(v) or ("holding a corner (not moving)" if stuck() else None)
            if why:
                break
            s, e, phi = where()
            want = -sign * math.atan2(e, LOOK)             # lean towards the line...
            lim = 0.35 if s < -0.55 else 0.12              # ...but hardly between the posts
            w = 2.5 * wrap(clip(want, lim) - phi)
            send(v if s < -0.5 or s > 0.45 else sign * SLOW, clip(w, 0.5))
            wait(0.04)
        return why

    def moves(goal, text):
        """Too tight to simply turn: plan a few moves with the real body, do two, look again."""
        for _ in range(7):
            look(2)
            x, y = points()
            near = np.hypot(x, y) < 2.6
            x, y = x[near], y[near]
            todo = tight.plan(x, y, lambda px, py, a: goal(px, py, a, x, y))
            if todo is None:
                say(f"{text}: no way found from here")
                return False
            if not todo:
                return True
            say(f"{text}: " + ", ".join(
                f"turn {math.degrees(d):+.0f} deg" if k == "turn" else f"{'forward' if d > 0 else 'back'} "
                f"{abs(d) * 100:.0f} cm" for k, d in todo))
            for k, d in todo[:2]:
                if k == "turn":
                    turn(wrap(where()[2] + d), math.radians(3), max_s=8)
                else:
                    straight(d)
        return False

    def on_line(px, py):
        """A point in the robot frame -> (s, e) on the door line."""
        s, e, phi = where()
        return (s + px * math.cos(phi) - py * math.sin(phi), e + px * math.sin(phi) + py * math.cos(phi))

    def roomy(px, py, a, x, y):
        """Room to turn there, and (with a door) behind the door."""
        return (free or on_line(px, py)[0] > 0.40) and float(np.min(np.hypot(x - px, y - py), initial=9.0)) > 0.40

    def lined_up(px, py, a, x, y):
        s, e = on_line(px, py)
        return gate - 0.40 < s < gate + 0.02 and abs(e) < min(0.03, max(0.6 * spare(), 0.01)) and abs(wrap(where()[2] + a)) < math.radians(4.5)

    def ready():
        """On the line and straight enough for this door? -> (ok, text)"""
        s, e, phi = where()
        # where the body will be when its front reaches the posts (it may be leaning towards
        # the line on purpose), and a slanted body is wider: 0.19 m * sin(phi) on each side
        need = abs(e + (-0.32 - s) * math.tan(phi)) + HALF_LEN * abs(math.sin(phi))
        ok = need < max(spare() - 0.005, 0.010) and abs(phi) < math.radians(6)
        return ok, (f"{e * 100:+.1f} cm off the line, {math.degrees(phi):+.1f} deg "
                    f"(door {line['w'] or 0:.2f} m, {spare() * 100:.1f} cm spare each side)")

    gate = -(HALF_LEN + 0.16 + GATE)                       # body front just before the posts
    result = None
    try:
        if free:
            ok = moves(roomy, "getting free")
            stop()
            finish(0 if ok else 1)
        look()
        s, e, phi = where()
        say(f"--- door at x={lx:.2f} y={ly:.2f}, through it facing {ldeg:.0f} deg, to {s_end:.2f} m past it")
        say(f"start: {-s:.2f} m before the door, {e * 100:+.0f} cm off its line, facing "
            f"{math.degrees(phi):+.0f} deg, door {line['w'] or 0:.2f} m wide (lidar)")
        if "--look" in args:
            finish(0)

        for attempt in range(1, 6):
            s, e, phi = where()
            if (abs(phi) > math.radians(15) and turn_room() < 0.015) or abs(e) > 0.25:
                moves(lined_up, "tight here, lining up")
                s, e, phi = where()
            # 1. across the line? drive (or back up) until the line is under the robot
            if abs(e) > 0.04 and abs(math.sin(phi)) > 0.45 and s < gate + 0.15:
                d = -e / math.sin(phi)
                if abs(d) < 0.8:
                    say(f"line is {abs(d):.2f} m {'ahead' if d > 0 else 'behind'}: driving onto it")
                    straight(d)
                    look(2)
                    s, e, phi = where()
            # 2. face along it
            if abs(phi) > math.radians(15):
                if turn_room() < 0.01:
                    say(f"tight for turning here ({turn_room() * 100:.0f} cm)")
                turn(0.0, math.radians(4))
                look(2)
            # 3. follow the line to the door posts, and check
            why = follow(gate, FAST) if where()[0] < gate else None
            ok, text = ready()
            if not ok:
                stop()
                look(3)
                # lean a little towards the line, so the last centimetres go away while driving
                turn(clip(-math.atan2(where()[1], LOOK), 0.09),
                     math.radians(1.0 if spare() < 0.035 else 2), max_s=5)
                look(2)
                ok, text = ready()
            say(f"at the door posts: {text}{'' if ok else ' -> not good enough'}")
            # 4. through
            if ok:
                why = follow(s_end, FAST)
                if why is None:
                    stop()
                    result = f"THROUGH, {where()[0]:.2f} m past the door"
                    if turn_room() < 0.01:
                        moves(roomy, "tight behind the door")
                    break
                stop()
                say(f"something {why}, {where()[0]:+.2f} m from the middle of the door")
                if where()[0] > 0.35:                      # body is out of the posts already
                    result = f"THROUGH, but stopped {where()[0]:.2f} m past the door: something {why}"
                    moves(roomy, "tight behind the door")
                    break
            if attempt == 5:
                break
            # 5. back along the line (this also steers onto it), and come again
            say("backing up along the line to come again")
            b = follow(max(gate - 0.42, -1.1), -SLOW)
            stop()
            if b:
                say(f"can't back further: something {b}")
            look(3)
            if b:                                          # no room to correct by reversing
                moves(lined_up, "tight here, lining up")
        if result is None:
            result = "STOPPED: could not get through in 5 tries"
    except KeyboardInterrupt:
        result = "Ctrl+C"
    stop()
    say(result)
    finish(0 if result.startswith("THROUGH") else 1)


if __name__ == "__main__":
    main()
