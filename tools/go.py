"""Go to any room from wherever the robot is. Finds narrow doors on the way by itself.
    python3 tools/go.py hall               go to the hall
    python3 tools/go.py hall start         hall, then back to the start
    python3 tools/go.py --plan room_1      only show the plan and doors (robot does not move)
    python3 tools/go.py --list             list rooms
    python3 tools/go.py --exact room_2     stop exactly on the label, not inside the room
Needs navigation running. Ctrl+C stops the robot.

How: ask Nav2 for a path -> measure the free width along it on the map -> where it is
narrower than NARROW_M (a door for this 65 cm robot), Nav2 drives to a spot in front of
the door facing through it, then tools/pass_door.py drives through using the live lidar
-> plan again from there -> repeat until the room is reached."""
import math
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import ClearEntireCostmap
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import go_safe  # noqa: E402
import nav_watch  # noqa: E402

NARROW_M = 0.85        # wall-to-wall map width below this = door (map shows ~6 cm less than real;
                       # Nav2 itself manages the ~1 m corridors)
CLOSE_M = 0.45         # narrow bits closer than this are always one doorway
MERGE_M = 0.80         # narrow bits closer than this along the path are one door
SPIN_CLEAR = 0.40      # the robot needs this much room around it to turn in place
TURN_CLEAR = 0.36      # ...at the very least (corners at 0.375 m, map walls are ~2 cm thick)
ROOM_CLEAR = 0.45      # at least this far from walls = open room floor (wider than any door)
NEAR_ENTRY = 0.5       # m: this close to a door's line-up spot, skip Nav2 (lidar does the rest)
STALL_STEPS = 6        # give up after this many plans in a row without getting closer
MAX_MIN = 10           # ...or after this many minutes for one room
MIN_FIT = 0.75         # below this the robot is re-located from the lidar first

ROOT = HERE.parent
meta = yaml.safe_load((ROOT / "maps" / "home.yaml").read_text())
img = cv2.imread(str(ROOT / "maps" / meta["image"]), cv2.IMREAD_GRAYSCALE)
RES, (OX, OY) = meta["resolution"], meta["origin"][:2]
WALL_DIST = cv2.distanceTransform((img >= 100).astype(np.uint8), cv2.DIST_L2, 5) * RES


def is_wall(x, y):
    c, r = int((x - OX) / RES), img.shape[0] - 1 - int((y - OY) / RES)
    return not (0 <= r < img.shape[0] and 0 <= c < img.shape[1]) or img[r, c] < 100


def across(x, y, heading, reach=0.8):
    """Walls left and right of (x, y), across the travel direction.
    -> (width, centre_x, centre_y); width is large (2*reach) where it is open."""
    nx, ny = -math.sin(heading), math.cos(heading)     # left
    hit = []
    for side in (1, -1):
        d = 0.0
        while d < reach and not is_wall(x + side * d * nx, y + side * d * ny):
            d += RES / 2
        hit.append(d)
    left, right = hit
    off = (left - right) / 2
    return left + right, x + off * nx, y + off * ny


def clearance(x, y):
    c, r = int((x - OX) / RES), img.shape[0] - 1 - int((y - OY) / RES)
    if 0 <= r < img.shape[0] and 0 <= c < img.shape[1]:
        return WALL_DIST[r, c]
    return 0.0


def inside(room, max_move=2.5):
    """A spot well inside the room: the most open place near the label, in the open area
    the label faces (doors are narrower than ROOM_CLEAR, so this never crosses into
    another room). Works on any map; nothing is stored per room."""
    x, y, yaw = room["x"], room["y"], room.get("yaw", 0.0)
    n, lab = cv2.connectedComponents((WALL_DIST >= ROOM_CLEAR).astype(np.uint8), connectivity=8)
    seed = None
    for d in np.arange(0, 1.6, RES):                    # walk forward from the label
        px, py = x + d * math.cos(yaw), y + d * math.sin(yaw)
        if is_wall(px, py):
            break
        r, c = img.shape[0] - 1 - int((py - OY) / RES), int((px - OX) / RES)
        if lab[r, c]:
            seed = lab[r, c]
            break
    if seed is None:
        return dict(room)
    rr, cc = np.nonzero(lab == seed)
    px, py = OX + (cc + 0.5) * RES, OY + (img.shape[0] - 1 - rr + 0.5) * RES
    dist = np.hypot(px - x, py - y)
    score = WALL_DIST[rr, cc] - 0.25 * dist             # open, but not far from the label
    score[dist > max_move] = -9
    k = int(np.argmax(score))
    return dict(room, x=float(px[k]), y=float(py[k]))


def plan(node, client, room):
    goal = ComputePathToPose.Goal()
    goal.goal = PoseStamped()
    goal.goal.header.frame_id = "map"
    goal.goal.pose.position.x, goal.goal.pose.position.y = float(room["x"]), float(room["y"])
    goal.goal.pose.orientation.z = math.sin(room["yaw"] / 2)
    goal.goal.pose.orientation.w = math.cos(room["yaw"] / 2)
    goal.planner_id = "GridBased"
    fut = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10)
    if not fut.result() or not fut.result().accepted:
        return None
    res = fut.result().get_result_async()
    rclpy.spin_until_future_complete(node, res, timeout_sec=20)
    if not res.result() or res.result().status != 4:
        return None
    return np.array([(p.pose.position.x, p.pose.position.y) for p in res.result().result.path.poses])


WALLS = np.argwhere(img < 100)
WX, WY = OX + (WALLS[:, 1] + 0.5) * RES, OY + (img.shape[0] - 1 - WALLS[:, 0] + 0.5) * RES


def door_line(c, heading, span=50, reach=0.45):
    """Widest straight strip through the narrow place c, within span deg of heading.
    -> (width, middle point, direction) or None."""
    best = None
    for deg in range(-span, span + 1, 2):
        t = heading + math.radians(deg)
        u = (WX - c[0]) * math.cos(t) + (WY - c[1]) * math.sin(t)
        v = -(WX - c[0]) * math.sin(t) + (WY - c[1]) * math.cos(t)
        vs = np.sort(np.r_[-0.9, v[(np.abs(u) < reach) & (np.abs(v) < 0.9)], 0.9])
        gaps, mids = np.diff(vs), (vs[1:] + vs[:-1]) / 2
        for g, m in zip(gaps, mids):
            if abs(m) < 0.3 and (best is None or g - 0.0005 * abs(deg) > best[0]):
                best = (g - 0.0005 * abs(deg), g, np.array([c[0] - m * math.sin(t), c[1] + m * math.cos(t)]), t)
    return best and (float(best[1]), best[2], math.atan2(math.sin(best[3]), math.cos(best[3])))


def doors(path):
    """All narrow doors along the path, in order: dict(start, end = where on the path,
    width, centre and axis = the straight line through the door, entry = where to line up,
    stop = how far behind the door to stop). All from the planned path and the map."""
    if len(path) < 3:
        return []
    seg = np.diff(path, axis=0)
    s = np.concatenate([[0], np.cumsum(np.hypot(*seg.T))])
    head = np.arctan2(seg[:, 1], seg[:, 0])
    head = np.append(head, head[-1])
    info = [across(x, y, h) for (x, y), h in zip(path, head)]
    narrow = np.array([w < NARROW_M for w, _, _ in info])

    def turn(a, b):
        return abs(math.atan2(math.sin(head[b] - head[a]), math.cos(head[b] - head[a])))

    found, i = [], 0
    while i < len(path):
        if not narrow[i]:
            i += 1
            continue
        j = i
        while True:          # join nearby narrow bits, but only on a straight stretch
            nxt = [k for k in range(j + 1, len(path)) if narrow[k] and s[k] - s[j] < MERGE_M]
            # one doorway if the gap between them is too short to stop in (< robot length
            # + a little), or a bit longer but straight on
            if not nxt or (s[nxt[0]] - s[j] > CLOSE_M and turn(j, nxt[0]) > math.radians(25)):
                break
            j = nxt[0]
        k = i + int(np.argmin([w for w, _, _ in info[i:j + 1]]))
        # The line through the door: the widest straight strip for the body, from 0.45 m
        # before the narrowest place to 0.45 m after it, within 50 deg of the path.
        near = path[(s > s[k] - 0.4) & (s < s[k] + 0.4)]
        line = door_line(info[k][1:], math.atan2(*(near[-1] - near[0])[::-1]))
        if line is None:
            i = j + 1
            continue
        width, c, axis = line
        v = np.array([math.cos(axis), math.sin(axis)])
        on = lambda d: c + d * v                           # noqa: E731  (a point on the line)

        def runs_free(d):
            """The body can drive along the line from d to the door."""
            return all(clearance(*on(q)) >= 0.30 for q in np.arange(d, -0.45, 0.05))

        # where to line up: on the line, with room to turn; ~0.7 m before the door is best
        spots = [d for d in np.arange(-1.3, -0.49, 0.05) if runs_free(d)]
        room = lambda d: min(clearance(*on(d)), SPIN_CLEAR) - 0.1 * abs(d + 0.7)  # noqa: E731
        d_in = max(spots, key=room) if spots else -0.5
        # where to stop behind it: the first place with room to turn, else the roomiest
        outs = np.arange(0.45, 1.11, 0.05)
        d_out = next((d for d in outs if clearance(*on(d)) >= SPIN_CLEAR), None)
        if d_out is None:
            d_out = max(outs, key=lambda d: clearance(*on(d)) - 0.1 * d)
        e = on(d_in)
        if clearance(*e) < TURN_CLEAR:
            # No room to turn in front of the door: wait at the nearest roomy place on the path
            # before it; pass_door gets onto the line from there with small planned moves.
            back = [q for q, sq in zip(path, s) if sq < s[k] - 0.45 and clearance(*q) >= SPIN_CLEAR
                    and math.dist(q, c) < 1.3]
            if back:
                e = back[-1]
        found.append(dict(start=float(s[i]), end=float(s[j]), width=float(width),
                          centre=(float(c[0]), float(c[1])), entry=(float(e[0]), float(e[1])),
                          axis=float(axis), stop=float(d_out), total=float(s[-1])))
        i = j + 1
    # Two doors close together: stop behind the first exactly where the second one's line
    # crosses, so the robot only has to turn there (not shuffle sideways).
    for d1, d2 in zip(found, found[1:]):
        (x1, y1), a1, (x2, y2), a2 = d1["centre"], d1["axis"], d2["centre"], d2["axis"]
        det = math.sin(a2 - a1)
        if abs(det) < 0.4:
            continue
        t = ((x2 - x1) * math.sin(a2) - (y2 - y1) * math.cos(a2)) / det      # along line 1
        q = (x1 + t * math.cos(a1), y1 + t * math.sin(a1))
        before2 = (x2 - q[0]) * math.cos(a2) + (y2 - q[1]) * math.sin(a2)
        if 0.3 < t < 1.3 and before2 > 0.45 and clearance(*q) >= TURN_CLEAR:
            d1["stop"] = float(t)
    return found


def first_door(path):
    d = doors(path)
    return d[0] if d else None


def fit_now(node, w):
    end = time.monotonic() + 3
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        _, fit = w.line(0)
        if fit is not None:
            return fit
    return None


def clear_costmaps(node):
    """Forget old obstacle marks (e.g. door jambs seen at a slant): the live sensors re-add
    whatever is really there within a second."""
    for srv in ("global_costmap/clear_entirely_global_costmap",
                "local_costmap/clear_entirely_local_costmap"):
        c = node.create_client(ClearEntireCostmap, srv)
        if c.wait_for_service(timeout_sec=2):
            rclpy.spin_until_future_complete(node, c.call_async(ClearEntireCostmap.Request()),
                                             timeout_sec=5)


def recover(node, w):
    """After a failed leg: re-find the robot from the lidar if it is lost, forget old marks."""
    fit = fit_now(node, w)
    if fit is None or fit < MIN_FIT:
        print(f"position doubtful ({0 if fit is None else fit:.0%}): re-locating from the lidar")
        subprocess.run([sys.executable, str(HERE / "set_pose.py")])
        time.sleep(1.0)
    clear_costmaps(node)


def plan_hard(node, planner, room, name):
    """Plan; if blocked, clear old marks and try again a few times, then try the label."""
    for attempt in range(6):
        path = plan(node, planner, room)
        if path is not None:
            return path, room
        if attempt == 0:
            print(f"{name}: no path yet, clearing old obstacle marks and re-planning...")
        clear_costmaps(node)
        time.sleep(0.5 + 0.3 * attempt)
    return None, room


def show_plan(name, path, found, step):
    """Print what was decided: the route and every narrow door on it."""
    length = np.hypot(*np.diff(path, axis=0).T).sum()
    print(f"\n=== {'plan' if step == 0 else 're-plan'} to {name}: {length:.1f} m, "
          f"{len(found)} narrow door(s) on the way")
    for k, d in enumerate(found):
        print(f"  {k + 1}. door {d['width']:.2f} m wide (map) at x={d['centre'][0]:.2f} "
              f"y={d['centre'][1]:.2f}, {d['start']:.1f} m ahead: line up at "
              f"x={d['entry'][0]:.2f} y={d['entry'][1]:.2f} facing {math.degrees(d['axis']):.0f} deg, "
              f"stop {d['stop']:.2f} m behind it")
    print(f"  {'next: door 1' if found else 'next: Nav2 drives the rest'}, "
          f"then plan again from there" if found else "  Nav2 drives all the way")


def robot_xy(w):
    try:
        x, y, _ = w.pose("map", "base_link")
        return x, y
    except Exception:
        return None


def unstick():
    print("--- unstick: moving to a place with room to turn")
    sys.stdout.flush()
    if subprocess.run([sys.executable, str(HERE / "pass_door.py"), "--free"]).returncode == 0:
        return True
    return subprocess.run([sys.executable, str(HERE / "unstick.py"), "0.3"]).returncode == 0


def free_if_tight(w):
    """Nav2 can't turn this wide robot in a tight corner: plan it out with the real body."""
    here = robot_xy(w)
    if here is not None and clearance(*here) < SPIN_CLEAR - 0.02:
        unstick()


def go(node, w, nav, planner, name, room, f, dry, label=None):
    """Plan -> act -> plan again, until the room is reached.
    It never gives up because one move failed: after a failure it escalates
    (clear old marks -> re-find position -> unstick move) and plans again. It gives up only
    when the robot stops getting closer (STALL_STEPS plans in a row) or after MAX_MIN minutes."""
    t0 = time.monotonic()
    best_left, stall, trouble = None, 0, 0
    door_fails = {}
    for step in range(60):
        if time.monotonic() - t0 > MAX_MIN * 60:
            print(f"{name}: still not there after {MAX_MIN} minutes: stopping")
            return False
        path, room = plan_hard(node, planner, room, name)
        if path is None and label is not None and label is not room:
            print(f"{name}: cannot reach the open spot, trying the label itself")
            room = label
            path, room = plan_hard(node, planner, room, name)
        if path is None:
            if trouble < 3:                            # maybe the robot itself is boxed in
                trouble += 1
                recover(node, w)
                unstick()
                continue
            print(f"no path to {name}: something really blocks every way there "
                  "(see RViz), or the robot's position is wrong")
            return False
        found = doors(path) or []
        here = robot_xy(w)
        # Standing just behind a door it came through: that door is done, don't go back to it.
        while found and here is not None and 0.15 < (
                (here[0] - found[0]["centre"][0]) * math.cos(found[0]["axis"])
                + (here[1] - found[0]["centre"][1]) * math.sin(found[0]["axis"])) < 1.0 \
                and math.dist(here, found[0]["centre"]) < 1.0:
            found.pop(0)
        show_plan(name, path, found, step)
        if dry:
            return True

        # progress: is the way left getting shorter?
        left = float(np.hypot(*np.diff(path, axis=0).T).sum())
        if best_left is None or left < best_left - 0.2:
            best_left, stall = left, 0
        else:
            stall += 1
            if stall >= STALL_STEPS:
                print(f"{name}: no progress in {STALL_STEPS} tries ({left:.1f} m still to go): stopping")
                return False
        door = found[0] if found else None
        here = robot_xy(w)
        at_door = door is not None and here is not None and \
            math.dist(here, door["entry"]) <= NEAR_ENTRY + 0.3
        # going round in circles away from doors: shake it up. At a door never: there the
        # door crossing lines itself up and backs off by itself, so just try the door again.
        if stall >= 2 and not at_door:
            recover(node, w)
            unstick()
            continue
        if not door:                                   # open way: Nav2 drives the rest
            if go_safe.drive(node, w, nav, name, room, f):
                return True
            print(f"{name}: Nav2 did not arrive: clearing old marks and re-planning")
            recover(node, w)
            free_if_tight(w)
            continue

        key = (round(door["centre"][0] * 2) / 2, round(door["centre"][1] * 2) / 2)
        here = robot_xy(w)
        far = here is None or math.dist(here, door["entry"]) > NEAR_ENTRY
        if far:
            # line up roughly with Nav2 (it can't turn precisely with this motor bridge);
            # pass_door then turns and finds the exact way through with the lidar
            entry = dict(x=door["entry"][0], y=door["entry"][1], yaw=door["axis"], tol=(0.15, 0.30))
            ok = go_safe.drive(node, w, nav, f"{name}: line up at the door", entry, f)
            here = robot_xy(w)
            if not ok and (here is None or math.dist(here, door["entry"]) > NEAR_ENTRY + 0.1):
                print("could not reach the line-up spot: re-planning")
                recover(node, w)
                free_if_tight(w)
                continue
            if not ok:
                print("close enough to the door: the lidar takes over from here")
        else:
            print(f"already at the door ({math.dist(here, door['entry']):.2f} m from the line-up "
                  "spot): the lidar turns and drives through")
        sys.stdout.flush()
        r = subprocess.run([sys.executable, str(HERE / "pass_door.py"), "--line",
                            f"{door['centre'][0]:.3f},{door['centre'][1]:.3f},{math.degrees(door['axis']):.1f}",
                            "--end", f"{door['stop']:.2f}"])
        clear_costmaps(node)                           # jambs seen up close are often misplaced
        if r.returncode != 0:
            door_fails[key] = door_fails.get(key, 0) + 1
            print(f"door crossing {door_fails[key]} stopped (reason above, also in "
                  "log/pass_door.txt): re-planning")
            if door_fails[key] >= 4:
                print(f"this door stopped the robot {door_fails[key]} times: stopping here "
                      "(see log/pass_door.txt for the door width and the reasons)")
                return False
            if door_fails[key] == 2:                   # line up again from a bit further out
                recover(node, w)
            stall = max(0, stall - 1)                  # a real try at the door is not circling
        else:
            stall = 0
    print(f"{name}: too many steps: stopping")
    return False


def main():
    args = sys.argv[1:]
    rooms = yaml.safe_load((ROOT / "maps" / "rooms.yaml").read_text())
    real = {n: r for n, r in rooms.items() if not n.startswith("door_")}
    if not args or "--list" in args:
        for n, r in sorted(real.items()):
            print(f"{n:12s} x={r['x']:+.2f} y={r['y']:+.2f}")
        if not args:
            print(__doc__)
        return
    dry = "--plan" in args
    exact = "--exact" in args
    names = [a for a in args if not a.startswith("--")]
    for n in names:
        if n not in real:
            raise SystemExit(f"no room '{n}'. Rooms: {', '.join(sorted(real))}")
    rclpy.init()
    node = rclpy.create_node("go")
    w = nav_watch.Watcher(node)
    nav = ActionClient(node, go_safe.NavigateToPose, "navigate_to_pose")
    planner = ActionClient(node, ComputePathToPose, "compute_path_to_pose")
    if not nav.wait_for_server(timeout_sec=10) or not planner.wait_for_server(timeout_sec=10):
        raise SystemExit("Nav2 not running: start navigation.launch.py")
    fit = fit_now(node, w)
    print(f"position check: {fit:.0%} of the lidar matches the map" if fit is not None else "no position yet")
    if fit is None or fit < MIN_FIT:
        print("re-locating the robot from the lidar...")
        if subprocess.run([sys.executable, str(HERE / "set_pose.py")]).returncode != 0:
            raise SystemExit("could not find the robot on the map")
        time.sleep(1.0)
    ok = True
    try:
        with open(ROOT / "log" / "go.txt", "w") as f:
            for n in names:
                goal = real[n] if exact or n == "start" else inside(real[n])
                if goal is not real[n]:
                    print(f"{n}: going inside the room to x={goal['x']:.2f} y={goal['y']:.2f} "
                          f"(label at x={real[n]['x']:.2f} y={real[n]['y']:.2f})")
                if not go(node, w, nav, planner, n, goal, f, dry, label=real[n]):
                    ok = False
                    break
    finally:
        if not dry:
            go_safe.set_tolerance(node, 0.25, 0.5)
        node.destroy_node()
        rclpy.shutdown()
    if not dry:
        print(f"\n{'DONE: reached ' + names[-1] if ok else 'NOT finished'}")


if __name__ == "__main__":
    main()
