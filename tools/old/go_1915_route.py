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
HALF_W = 0.33          # half the robot's width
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


def doors(path):
    """All narrow doors along the path, in order: dict(start, end, width, centre, entry,
    heading, pass_m, from_here). Everything is taken from the planned path and the map."""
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

    def at(d):
        k = int(np.searchsorted(s, min(max(d, 0.0), s[-1])))
        return path[min(k, len(path) - 1)]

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
        width, mx, my = info[k]                            # middle of the narrowest cut

        def resample(d0, d1):
            """The planned path from d0 to d1 m along it, a point every 5 cm."""
            d = np.arange(d0, d1 + 1e-6, 0.05)
            return np.c_[np.interp(d, s, path[:, 0]), np.interp(d, s, path[:, 1])], d

        def dir_at(d, span=0.3):
            a, b = resample(max(d - span / 2, 0.0), min(d + span / 2, s[-1]))[0][[0, -1]]
            return math.atan2(b[1] - a[1], b[0] - a[0])

        # line-up spot ON THE PATH (the path already bends for diagonal / L-shaped
        # doorways): nearest spot 0.6-1.4 m before the narrowest point with room to turn,
        # else the roomiest of them
        from_here = s[k] <= 0.6 + 0.15
        if from_here:
            d_entry = 0.0
        else:
            cands = [(d, clearance(*resample(d, d)[0][0]))
                     for d in np.arange(s[k] - 0.6, max(s[k] - 1.4, 0.0) - 1e-6, -0.05)]
            good = [d for d, c in cands if c >= SPIN_CLEAR]
            d_entry = good[0] if good else max(cands, key=lambda t: t[1])[0]
        # the crossing ends past the narrow part where there is room to turn (Nav2 takes
        # over there), 0.3-1.5 m after it
        d_exit = None
        for d in np.arange(s[j] + 0.3, min(s[j] + 1.5, s[-1]) + 1e-6, 0.05):
            if clearance(*resample(d, d)[0][0]) >= SPIN_CLEAR:
                d_exit = d
                break
        if d_exit is None:
            d_exit = min(s[j] + 1.0, s[-1])
        route, rd = resample(d_entry, d_exit)
        e = route[0]
        found.append(dict(start=float(s[i]), end=float(s[j]), width=float(width),
                          centre=(float(mx), float(my)), entry=(float(e[0]), float(e[1])),
                          heading=dir_at(d_entry + 0.15),           # line-up direction
                          axis=dir_at(s[k]),                         # through the door
                          from_here=bool(from_here), route=route,
                          narrow=int(np.argmin(np.abs(rd - s[k]))),
                          pass_m=round(float(d_exit - d_entry), 2),
                          total=float(s[-1])))
        i = j + 1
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
              f"x={d['entry'][0]:.2f} y={d['entry'][1]:.2f} facing {math.degrees(d['heading']):.0f} deg, "
              f"then follow the path {d['pass_m']} m through it, kept in the middle by the lidar")
    print(f"  {'next: door 1' if found else 'next: Nav2 drives the rest'}, "
          f"then plan again from there" if found else "  Nav2 drives all the way")


def robot_xy(w):
    try:
        x, y, _ = w.pose("map", "base_link")
        return x, y
    except Exception:
        return None


def unstick():
    print("--- unstick: moving towards open space with the lidar")
    sys.stdout.flush()
    return subprocess.run([sys.executable, str(HERE / "unstick.py"), "0.3"]).returncode == 0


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
            continue

        key = (round(door["centre"][0] * 2) / 2, round(door["centre"][1] * 2) / 2)
        here = robot_xy(w)
        far = here is None or math.dist(here, door["entry"]) > NEAR_ENTRY
        if far:
            # line up roughly with Nav2 (it can't turn precisely with this motor bridge);
            # pass_door then turns and finds the exact way through with the lidar
            entry = dict(x=door["entry"][0], y=door["entry"][1], yaw=door["heading"], tol=(0.15, 0.30))
            ok = go_safe.drive(node, w, nav, f"{name}: line up at the door", entry, f)
            here = robot_xy(w)
            if not ok and (here is None or math.dist(here, door["entry"]) > NEAR_ENTRY + 0.1):
                print("could not reach the line-up spot: re-planning")
                recover(node, w)
                continue
            if not ok:
                print("close enough to the door: the lidar takes over from here")
        else:
            print(f"already at the door ({math.dist(here, door['entry']):.2f} m from the line-up "
                  "spot): the lidar turns and drives through")
        sys.stdout.flush()
        here = robot_xy(w)
        route = door["route"]
        if here is not None and not door["from_here"]:
            # start the route at the point nearest to where the robot really is
            route = route[int(np.argmin(np.hypot(*(route - here).T))):]
        narrow = door["narrow"] - (len(door["route"]) - len(route))   # -1: already past it
        r = subprocess.run([sys.executable, str(HERE / "pass_door.py"),
                            "--path", ";".join(f"{px:.3f},{py:.3f}" for px, py in route),
                            "--narrow", str(narrow)])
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
