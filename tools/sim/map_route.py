"""Plan a route on the saved map without Nav2 (only for offline checks)."""
import heapq, math
import numpy as np


def astar(go, a, b):
    R, (H, W) = go.RES, go.img.shape
    free = go.WALL_DIST >= 0.20
    cell = lambda x, y: (H - 1 - int((y - go.OY) / R), int((x - go.OX) / R))
    xy = lambda r, c: (go.OX + (c + .5) * R, go.OY + (H - 1 - r + .5) * R)
    s, g = cell(*a), cell(*b); pq, came, cost = [(0, s)], {s: None}, {s: 0}
    while pq:
        _, u = heapq.heappop(pq)
        if u == g: break
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                v = (u[0] + dr, u[1] + dc)
                if v == u or not (0 <= v[0] < H and 0 <= v[1] < W) or not free[v]: continue
                nc = cost[u] + math.hypot(dr, dc) * (1 + 0.5 / max(go.WALL_DIST[v], 0.05))
                if v not in cost or nc < cost[v]:
                    cost[v] = nc; came[v] = u
                    heapq.heappush(pq, (nc + math.hypot(v[0] - g[0], v[1] - g[1]), v))
    if g not in came: return None
    p, u = [], g
    while u: p.append(xy(*u)); u = came[u]
    return np.array(p[::-1])
