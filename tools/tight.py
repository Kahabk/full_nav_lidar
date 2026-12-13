"""Moves for places too tight to turn in, planned with the robot's real body and the live
lidar. Used by pass_door.py (nothing to run here).
The robot can drive straight, reverse, and turn on the spot. plan() searches the shortest
chain of those that keeps the 38 x 65 cm body off every lidar point, with few stops and
little reversing. Nothing about the house is stored."""
import heapq
import math

import cv2
import numpy as np

HALF_LEN, HALF_W = 0.19, 0.324
CELL, REACH, NYAW, STEP = 0.02, 1.5, 48, 0.04
DYAW = 2 * math.pi / NYAW
N = int(2 * REACH / CELL) + 1


def body_room(x, y, margin):
    """free[yaw, row, col]: can the body stand there? x, y = lidar points, robot frame."""
    img = np.zeros((N, N), np.uint8)
    c, r = np.round((x + REACH) / CELL).astype(int), np.round((y + REACH) / CELL).astype(int)
    ok = (c >= 0) & (c < N) & (r >= 0) & (r < N)
    img[r[ok], c[ok]] = 1
    k = int(math.ceil((math.hypot(HALF_LEN, HALF_W) + margin) / CELL)) + 1
    gx, gy = np.meshgrid(np.arange(-k, k + 1) * CELL, np.arange(-k, k + 1) * CELL)
    free = np.zeros((NYAW, N, N), bool)
    for i in range(NYAW):
        cs, sn = math.cos(i * DYAW), math.sin(i * DYAW)
        body = (np.abs(gx * cs + gy * sn) <= HALF_LEN + margin) & (np.abs(-gx * sn + gy * cs) <= HALF_W + margin)
        free[i] = cv2.dilate(img, body.astype(np.uint8)) == 0     # the body is symmetric
    return free


def plan(x, y, goal, margins=(0.02, 0.01, 0.0, -0.01), limit=150000):
    """goal(x, y, yaw) -> True where the robot wants to be (robot frame, now = 0, 0, 0).
    -> list of ("turn", rad) / ("drive", m), [] if already there, None if there is no way."""
    for margin in margins:
        free = body_room(x, y, margin)

        def fits(px, py, i):
            c, r = int(round((px + REACH) / CELL)), int(round((py + REACH) / CELL))
            return 0 <= c < N and 0 <= r < N and free[i % NYAW, r, c]

        if not fits(0.0, 0.0, 0):
            continue
        key = lambda px, py, i, a: (round(px / STEP), round(py / STEP), i % NYAW, a)  # noqa: E731
        heap, best, back, back_cost, n = [(0.0, 0, 0.0, 0.0, 0, "")], {}, {}, {}, 0
        while heap and n < limit:
            g, _, px, py, i, a = heapq.heappop(heap)
            k = key(px, py, i, a)
            if k in best:
                continue
            best[k] = g
            if goal(px, py, math.atan2(math.sin(i * DYAW), math.cos(i * DYAW))):
                out = []
                while k in back:
                    k, act = back[k]
                    out.append(act)
                return merge(out[::-1])
            cs, sn = math.cos(i * DYAW), math.sin(i * DYAW)
            for act, qx, qy, j, cost in (("F", px + STEP * cs, py + STEP * sn, i, 0.04),
                                         ("B", px - STEP * cs, py - STEP * sn, i, 0.08),
                                         ("L", px, py, i + 1, 0.03), ("R", px, py, i - 1, 0.03)):
                if not fits(qx, qy, j):
                    continue
                q = key(qx, qy, j, act)
                if q in best:
                    continue
                c = g + cost + (0.15 if act != a else 0.0)
                if c < back_cost.get(q, 9e9):
                    back[q] = (k, act)
                    back_cost[q] = c
                    n += 1
                    heapq.heappush(heap, (c, n, qx, qy, j, act))
    return None


def merge(acts):
    out = []
    for a in acts:
        kind, d = {"F": ("drive", STEP), "B": ("drive", -STEP), "L": ("turn", DYAW), "R": ("turn", -DYAW)}[a]
        if out and out[-1][0] == kind and out[-1][1] * d > 0:
            out[-1] = (kind, out[-1][1] + d)
        else:
            out.append((kind, d))
    return out
