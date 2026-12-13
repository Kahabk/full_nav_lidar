"""Advanced free-space planner for a floor mask (camera-based navigation).

Input : floor_mask  uint8 HxW, 255 = walkable
Output: dict with target, steering, speed, blocked flag, free distances, debug masks

Backward compatible: plan(floor_mask) still exists and returns every key the
old version returned (target_x, clearance, blocked, left_free, right_free, safe, width).
"""
import math

import cv2
import numpy as np

import config


def _cfg(name, default):
    return getattr(config, name, default)


class Planner:
    def __init__(self):
        self.reset()

    def reset(self):
        """Clear temporal state (call when the camera/video changes)."""
        self.prev_target = None      # smoothed target, normalised 0..1
        self.blocked = False
        self.clear_count = 0         # consecutive clear frames while blocked
        self.escape_dir = 0          # -1 = turn left, +1 = turn right, 0 = none

    def reset_target(self):
        """Forget the smoothed heading (after a scan/turn the old one points nowhere)."""
        self.prev_target = None

    # ------------------------------------------------------------------
    def _blocked_result(self, W, H):
        self.blocked = True
        self.clear_count = 0
        if self.escape_dir == 0:
            self.escape_dir = 1
        return {
            "target_x": None, "clearance": 0.0, "path_clearance": 0.0, "blocked": True,
            "left_free": 0.0, "right_free": 0.0,
            "safe": np.zeros((H, W), np.uint8), "width": W,
            "steer": 0.0, "angle_deg": 0.0, "speed": 0.0,
            "turn_hint": self.escape_dir, "free_dist_m": None,
            "corridors": [],
        }

    # ------------------------------------------------------------------
    def _free_distance_m(self, heights, ph, s, H):
        """Convert free pixel height per column into metres using the ground plane.
        Needs CAM_HEIGHT_M, CAM_PITCH_DEG (down is +), CAM_VFOV_DEG in config."""
        cam_h = _cfg("CAM_HEIGHT_M", None)
        if cam_h is None:
            return None
        pitch = math.radians(_cfg("CAM_PITCH_DEG", 20.0))
        vfov = math.radians(_cfg("CAM_VFOV_DEG", 50.0))
        max_range = _cfg("MAX_RANGE_M", 5.0)
        f = (H / 2.0) / math.tan(vfov / 2.0)
        y_full = (ph - heights) / s                       # row of the free-space tip
        angle = pitch + np.arctan((y_full - H / 2.0) / f)  # angle below horizon
        with np.errstate(divide="ignore", invalid="ignore"):
            d = np.where(angle > 0.02, cam_h / np.tan(angle), max_range)
        return np.clip(d, 0.0, max_range).astype(np.float32)

    # ------------------------------------------------------------------
    def plan(self, floor_mask):
        if floor_mask is None or floor_mask.size == 0:
            return self._blocked_result(1, 1)

        H, W = floor_mask.shape[:2]

        # 0. Work at low resolution (much faster, same decision quality)
        pw = min(_cfg("PLAN_WIDTH", 160), W)
        s = pw / W
        ph = max(8, int(round(H * s)))
        m = (floor_mask > 0).astype(np.uint8) * 255
        m = cv2.resize(m, (pw, ph), interpolation=cv2.INTER_NEAREST)

        # 1. Perspective-aware clearance: bigger margin near the robot, smaller far away
        k_near = max(1, int(round(_cfg("CLEARANCE_FRAC", 0.05) * pw)))
        k_far = max(1, int(round(k_near * _cfg("FAR_CLEARANCE_SCALE", 0.5))))
        e_near = cv2.erode(m, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k_near + 1,) * 2))
        e_far = cv2.erode(m, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k_far + 1,) * 2))
        split = int(_cfg("NEAR_ROW_RATIO", 0.6) * ph)
        rows = np.arange(ph)[:, None]
        safe = np.where(rows >= split, e_near, e_far).astype(np.uint8)

        # 2. Keep only the free region connected to the robot (bottom centre)
        n, lab = cv2.connectedComponents(safe, connectivity=8)
        band_h = max(2, int(0.04 * ph))
        rw = _cfg("ROBOT_WIDTH_FRAC", 0.30)
        c0, c1 = int(pw * (0.5 - rw / 2)), int(round(pw * (0.5 + rw / 2)))   # robot's lane
        band = lab[ph - band_h:, c0:c1]
        vals = band[band > 0]
        if vals.size == 0:                       # fallback: look across the whole bottom
            vals = lab[ph - band_h:, :][lab[ph - band_h:, :] > 0]
        if vals.size == 0:
            return self._blocked_result(W, H)
        comp = np.bincount(vals).argmax()
        connected = lab == comp

        # 3. Free height per column, counted up from the bottom edge
        rev = ~connected[::-1, :]
        has_block = rev.any(axis=0)
        first_block = rev.argmax(axis=0)
        heights = np.where(has_block, first_block, ph).astype(np.float32)

        sc = max(1, int(_cfg("SMOOTH_FRAC", 0.03) * pw) | 1)
        pad = sc // 2
        heights = np.convolve(np.pad(heights, pad, mode="edge"),
                              np.ones(sc) / sc, mode="valid")

        dist = self._free_distance_m(heights, ph, s, H)

        # 4. Corridors = runs of usable columns (vectorised)
        ok = heights >= _cfg("MIN_FREE_RATIO", 0.25) * ph
        edges = np.diff(np.concatenate(([0], ok.astype(np.int8), [0])))
        starts = np.where(edges == 1)[0]
        ends = np.where(edges == -1)[0] - 1

        w_prev = self.prev_target
        w_cons = _cfg("CONSISTENCY_WEIGHT", 0.3)
        corridors, best, best_score = [], None, -1e9
        for a, b in zip(starts, ends):
            width = b - a + 1
            if width < _cfg("MIN_CORRIDOR_RATIO", 0.15) * pw:
                continue
            depth = float(heights[a:b + 1].mean() / ph)
            center = (a + b) / 2.0
            seg = heights[a:b + 1]
            deepest = a + float(np.where(seg >= seg.max() * 0.95)[0].mean())  # centre of the deepest plateau
            aim = 0.5 * center + 0.5 * deepest
            score = depth + 0.5 * width / pw - 0.4 * abs(center - pw / 2) / (pw / 2)
            if w_prev is not None:               # stick to the previous choice
                score -= w_cons * abs(aim / pw - w_prev)
            corridors.append((int(a / s), int(b / s), round(float(score), 3)))
            if score > best_score:
                best_score, best = score, aim

        # 5. Clearance + blocked state with hysteresis (stop fast, resume slowly)
        clearance = float(heights[c0:c1].mean() / ph)
        left_free = float(heights[: pw // 2].mean() / ph)
        right_free = float(heights[pw // 2:].mean() / ph)

        stop = _cfg("STOP_RATIO", 0.30)
        resume = stop + _cfg("RESUME_MARGIN", 0.08)
        stop_m = _cfg("STOP_DIST_M", 0.8)

        # clearance along the chosen heading (not just straight ahead)
        if best is not None:
            hw = max(2, int(_cfg("PATH_HALF_WIDTH", 0.08) * pw))
            t = int(round(best))
            sl = slice(max(0, t - hw), min(pw, t + hw + 1))
        else:
            sl = slice(c0, c1)
        path_clear = float(heights[sl].mean() / ph)
        d_center = None
        if dist is not None:
            d_center = float(np.percentile(dist[sl], 20))

        raw_blocked = best is None or path_clear < stop
        if d_center is not None and d_center < stop_m:
            raw_blocked = True
        can_resume = best is not None and path_clear >= resume and \
            (d_center is None or d_center >= stop_m * 1.25)

        if not self.blocked:
            if raw_blocked:
                self.blocked = True
                self.clear_count = 0
        else:
            if can_resume:
                self.clear_count += 1
                if self.clear_count >= _cfg("RESUME_FRAMES", 3):
                    self.blocked = False
                    self.escape_dir = 0
            else:
                self.clear_count = 0

        # 6. Escape direction (sticky so the robot does not oscillate)
        if self.blocked and self.escape_dir == 0:
            self.escape_dir = 1 if right_free >= left_free else -1

        # 7. Target smoothing + steering command
        target_x = None
        steer = angle_deg = speed = 0.0
        if best is not None and not self.blocked:
            tn = best / pw
            a = _cfg("TARGET_ALPHA", 0.5)
            self.prev_target = tn if self.prev_target is None else a * tn + (1 - a) * self.prev_target
            target_x = float(self.prev_target * W)

            err = (self.prev_target - 0.5) * 2.0                   # -1 .. +1
            hfov = math.radians(_cfg("CAM_HFOV_DEG", 90.0))
            angle_deg = math.degrees(math.atan(err * math.tan(hfov / 2)))
            steer = float(np.clip(err, -1, 1))
            slow = _cfg("SLOW_RATIO", 0.6)
            speed = float(np.clip(path_clear / slow, 0.0, 1.0) * (1.0 - 0.5 * abs(err)))
        elif best is None:
            self.prev_target = None

        return {
            "target_x": target_x,
            "clearance": clearance,
            "path_clearance": path_clear,
            "blocked": bool(self.blocked),
            "left_free": left_free,
            "right_free": right_free,
            "safe": cv2.resize(connected.astype(np.uint8) * 255, (W, H),
                               interpolation=cv2.INTER_NEAREST),
            "width": W,
            # new fields
            "steer": steer,                  # -1 left .. +1 right
            "angle_deg": float(angle_deg),   # + = turn right
            "speed": speed,                  # 0..1 multiplier
            "turn_hint": int(self.escape_dir),   # when blocked: -1 left, +1 right
            "free_dist_m": d_center,         # None if camera params not set
            "corridors": corridors,          # (x_start, x_end, score) in full-res px
        }


# ----------------------------------------------------------------------
def draw_plan(frame, result, alpha=0.35):
    """Debug overlay: safe area in green, target line, status text."""
    out = frame.copy()
    H, W = out.shape[:2]
    green = np.zeros_like(out)
    green[:, :, 1] = 255
    safe = result["safe"] > 0
    out[safe] = cv2.addWeighted(out, 1 - alpha, green, alpha, 0)[safe]
    if result["target_x"] is not None:
        x = int(result["target_x"])
        cv2.line(out, (x, H - 1), (x, int(H * 0.5)), (0, 0, 255), 3)
        cv2.circle(out, (x, int(H * 0.5)), 8, (0, 0, 255), -1)
    status = "BLOCKED" if result["blocked"] else f"GO {result['angle_deg']:+.0f}deg v={result['speed']:.2f}"
    cv2.putText(out, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                (0, 0, 255) if result["blocked"] else (0, 255, 0), 2)
    return out


# ----------------------------------------------------------------------
# Backward-compatible functional API
_default = Planner()


def plan(floor_mask):
    return _default.plan(floor_mask)


def reset():
    _default.reset()
