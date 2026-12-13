import argparse
import sys
import time
from collections import deque

import cv2
import numpy as np

import config
from perception import FloorSegmenter
import planner
from controller import Controller



class StuckDetector:
    """Wheels are commanded to move but the view doesn't change = physically stuck
    (wheel caught, nose under furniture, pushing a wall the camera can't see...).

    Only TEXTURED pixels are compared: on a plain floor or wall nothing changes even
    when moving, so those views are simply "can't judge" instead of a false alarm.
    Brightness is normalised so auto-exposure changes don't count as motion."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.hist = deque()
        self.mode = None
        self.since = None
        self.last_score = None

    @staticmethod
    def _small(frame):
        g = cv2.cvtColor(cv2.resize(frame, (96, 54)), cv2.COLOR_BGR2GRAY)
        g = cv2.GaussianBlur(g, (3, 3), 0).astype(np.float32)
        return g - g.mean()

    def update(self, frame, mode):
        """mode: "fwd", "turn" or None (not moving)."""
        now = time.time()
        if mode != self.mode:
            self.reset()
            self.mode, self.since = mode, now
        if mode is None:
            return False
        window = config.STUCK_TIME if mode == "fwd" else config.STUCK_TURN_TIME
        g = self._small(frame)
        self.hist.append((now, g))
        while self.hist and now - self.hist[0][0] > window + 0.5:
            self.hist.popleft()
        t_old, g_old = self.hist[0]
        if now - self.since < window or now - t_old < 0.8 * window:
            return False
        grad = np.abs(cv2.Sobel(g_old, cv2.CV_32F, 1, 0)) + np.abs(cv2.Sobel(g_old, cv2.CV_32F, 0, 1))
        edges = grad > config.STUCK_EDGE
        if edges.sum() < 40:            # featureless view: can't tell, assume fine
            return False
        self.last_score = float(np.abs(g - g_old)[edges].mean())
        thr = config.STUCK_DIFF if mode == "fwd" else config.STUCK_TURN_DIFF
        if self.last_score < thr:
            self.reset()
            return True
        return False


class DarkDetector:
    """Too dark only after several dark frames; needs clearly brighter to clear."""

    def __init__(self):
        self.count = 0
        self.dark = False

    def update(self, frame):
        level = float(frame.mean())
        if level < config.DARK_LEVEL:
            self.count += 1
            if self.count >= config.DARK_FRAMES:
                self.dark = True
        elif level > config.DARK_LEVEL + 8:
            self.count = 0
            self.dark = False
        return self.dark


def draw(frame, p, danger, state, drive, left, right, fps):
    out = frame.copy()
    layer = np.zeros_like(out)
    layer[p["safe"] > 0] = (0, 255, 0)
    layer[danger > 0] = (0, 0, 255)
    out = cv2.addWeighted(out, 0.7, layer, 0.3, 0)
    h, w = out.shape[:2]
    rw = getattr(config, "ROBOT_WIDTH_FRAC", 0.30)       # robot's lane (tune ROBOT_WIDTH_FRAC)
    for fx in (0.5 - rw / 2, 0.5 + rw / 2):
        cv2.line(out, (int(fx * w), h - 1), (int(fx * w), int(h * 0.6)), (0, 255, 255), 1)
    if p["target_x"] is not None:
        cv2.line(out, (w // 2, h - 5), (int(p["target_x"]), h // 2), (255, 0, 0), 2)
    status = "DRIVE ON" if drive else "DRIVE OFF"
    cv2.putText(out, f"{status} {state} L={left:.0f} R={right:.0f} {fps:.0f}fps",
                (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1)
    cv2.putText(out, f"clear={p['clearance']:.2f} path={p.get('path_clearance', 0):.2f} "
                     f"blocked={p['blocked']} ang={p.get('angle_deg', 0):+.0f}",
                (5, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1)
    return out


def open_camera(index):
    cap = None
    if sys.platform.startswith("linux"):
        cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
    if cap is None or not cap.isOpened():
        cap = cv2.VideoCapture(index)          # Windows / macOS / fallback
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # fast wide modes
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, config.CAMERA_W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, config.CAMERA_H)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--drive", action="store_true", help="start with drive ON")
    ap.add_argument("--no-robot", action="store_true", help="perception test only")
    ap.add_argument("--camera", type=int, default=config.CAMERA_INDEX)
    args = ap.parse_args()

    cap = open_camera(args.camera)
    if not cap.isOpened():
        raise SystemExit("Cannot open camera")

    # Use the camera's real aspect ratio so the wide view is never stretched or cropped
    aw, ah = cap.get(cv2.CAP_PROP_FRAME_WIDTH), cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
    if aw > 0 and ah > 0:
        config.FRAME_H = int(round(config.FRAME_W * ah / aw / 2) * 2)
        config.MODEL_INPUT_H = max(32, int(round(config.MODEL_INPUT_W * ah / aw / 32)) * 32)
        print(f"[camera] {int(aw)}x{int(ah)} -> working {config.FRAME_W}x{config.FRAME_H}, "
              f"model {config.MODEL_INPUT_W}x{config.MODEL_INPUT_H}")

    seg = FloorSegmenter()
    ctrl = Controller()
    pl = planner.Planner()
    stuck_det = StuckDetector()
    dark_det = DarkDetector()
    bot = None
    if not args.no_robot:
        from esp32_client import Esp32Client
        bot = Esp32Client()

    margin = max(1, int(round(config.DANGER_MARGIN_FRAC * config.FRAME_W)))
    dil_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * margin + 1, 2 * margin + 1))

    drive = args.drive
    fps, t_prev = 0.0, time.time()
    last_state = None
    bad_frames = 0
    print("Click the CAMERA window. Keys: g = drive ON / reset, s = STOP, q = quit")

    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                bad_frames += 1
                if bot:
                    bot.stop()
                if bad_frames >= 30:
                    print("Camera keeps failing -> exiting")
                    break
                continue
            bad_frames = 0
            frame = cv2.resize(frame, (config.FRAME_W, config.FRAME_H))

            floor, danger, danger_close = seg.segment(frame)
            if floor is None:                      # fail-safe: never drive blind
                if bot:
                    bot.stop()
                continue

            safe_in = cv2.bitwise_and(floor, cv2.bitwise_not(cv2.dilate(danger, dil_kernel)))
            p = pl.plan(safe_in)

            dark = dark_det.update(frame)
            stuck = stuck_det.update(frame, ctrl.motion if drive else None)
            if stuck:
                print(f"[stuck] view frozen while moving ({stuck_det.mode}) -> recover")

            left, right = ctrl.command(p, danger_close, stuck, dark)
            seg.set_turning(ctrl.motion == "turn")
            if ctrl.state in ("SCAN", "ESCAPE", "RECOVER", "BACKUP"):
                pl.reset_target()          # old heading is meaningless after turning away

            if ctrl.state != last_state:
                print(f"[state] {ctrl.state}  clear={p['clearance']:.2f} "
                      f"path={p.get('path_clearance', 0):.2f} blocked={p['blocked']} "
                      f"wait={danger_close} dark={dark}")
                last_state = ctrl.state

            if bot:
                if drive:
                    bot.send(left, right)
                else:
                    bot.stop()

            now = time.time()
            fps = 0.9 * fps + 0.1 * (1.0 / max(now - t_prev, 1e-3))
            t_prev = now

            cv2.imshow("Camera", draw(frame, p, danger, ctrl.state, drive,
                                      left if drive else 0, right if drive else 0, fps))
            cv2.imshow("Segmentation", seg.labeled_view(frame, floor, danger))

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            elif key == ord("g"):
                drive = True
                ctrl.reset()
                seg.reset()
                pl.reset()
                stuck_det.reset()
                dark_det = DarkDetector()
            elif key == ord("s"):
                drive = False
                if bot:
                    bot.stop()
    finally:
        if bot:
            try:
                bot.stop()
            finally:
                bot.close()
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
