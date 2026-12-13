import time
from collections import deque

import config


def _clip(v, lo, hi):
    return max(lo, min(hi, v))


class Controller:
    """States: FORWARD, SPIN, SCAN, ESCAPE, BACKUP, WAIT, DARK, RECOVER, LOST.
    Returns (left, right): each a fraction (-1..1) of that wheel's tuned max.

    Decision rules
      * clear path      -> proportional drive (PD steering, speed from free space)
      * big heading err -> spin in short pulses toward the target
      * blocked         -> stop, SCAN toward the freer side until space opens up, then
                           COMMIT to that side for a moment (no turning straight back
                           into the obstacle = no left/right ping-pong)
      * blocked 3x in 20 s (cluttered area) -> ESCAPE: switch side, spin until lots of
                           space is open, then commit to driving out
      * physically stuck (wheels on, view frozen) -> RECOVER: reverse along the path
                           just driven, then spin away
      * person / stairs -> WAIT; if it doesn't move for WAIT_MAX_TIME, treat it as a
                           static obstacle and go around it slowly
      * too dark        -> DARK (stop)
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self.state = "FORWARD"
        self.err_s = 0.0
        self.prev_err = 0.0
        self.prev_t = None
        self.turn_t0 = None
        self.scan_dir = 1
        self.scan_t0 = 0.0
        self.scan_stop_until = 0.0
        self.scan_fail = 0
        self.last_scan_end = -1e9
        self.last_dir = 1
        self.clear_until = 0.0
        self.wait_t0 = None
        self.wait_override = False
        self.recover_back_until = 0.0
        self.recover_until = 0.0
        self.recover_dir = 1
        self.lost_since = None
        self.block_events = deque()
        self.scan_best = 0.0
        self.escape = False
        self.commit_until = 0.0          # after a scan: don't turn back toward the obstacle
        self.commit_dir = 0
        self.commit_strong = False       # escape commit: also avoid spinning
        self.backup_until = 0.0
        self.driving_forward = False     # moving straight-ish (stuck check)
        self.motion = None               # "fwd" / "turn" / None (stuck check, perception)

    # ------------------------------------------------------------------
    def _spin(self, direction, on_time, now):
        if self.turn_t0 is None:
            self.turn_t0 = now
        self.motion = "turn"
        phase = (now - self.turn_t0) % (on_time + config.TURN_OFF)
        if phase < on_time:
            s = config.TURN_SPEED
            return (s, -s) if direction > 0 else (-s, s)
        return (0.0, 0.0)

    def _drive(self, err, d_err, speed):
        """Proportional drive: speed from free space, steering from error."""
        lo = max(config.MIN_LEFT, config.MIN_RIGHT)
        v = lo + (config.BASE_SPEED - lo) * _clip(speed, 0.0, 1.0)
        turn = 0.0 if abs(err) < config.DEADBAND else config.KP * err + config.KD * d_err
        left = _clip(v + turn, config.MIN_LEFT, config.MAX_CMD)
        right = _clip(v - turn, config.MIN_RIGHT, config.MAX_CMD)
        self.motion = "fwd"
        self.driving_forward = True
        return (left, right)

    def _note_block(self, now):
        self.block_events.append(now)
        while self.block_events and now - self.block_events[0] > config.ESCAPE_WINDOW:
            self.block_events.popleft()

    def _start_scan(self, p, now):
        """Pick a search direction; detect 'trapped in clutter' and escalate."""
        self._note_block(now)
        if now - self.last_scan_end < config.SCAN_REPEAT_WINDOW:
            self.scan_fail += 1
        else:
            self.scan_fail = 0

        direction = p.get("turn_hint") or (1 if p["right_free"] >= p["left_free"] else -1)
        if now < self.commit_until and self.commit_dir:
            direction = self.commit_dir         # keep going the way we already chose
        if self.scan_fail >= 2:
            direction = -self.scan_dir          # this side keeps failing, try the other

        self.escape = len(self.block_events) >= config.ESCAPE_EVENTS
        if self.escape:
            direction = -self.scan_dir          # whatever we were doing keeps failing
            self.block_events.clear()
            self.scan_fail = 0

        self.scan_dir = direction
        self.scan_t0 = now
        self.scan_best = 0.0
        self.turn_t0 = None
        if self.escape and config.ALLOW_REVERSE:
            self.state = "BACKUP"
            self.backup_until = now + config.BACKUP_TIME
        else:
            self.state = "ESCAPE" if self.escape else "SCAN"
            self.scan_stop_until = now + config.STOP_PAUSE

    def _end_scan(self, now):
        self.last_scan_end = now
        self.commit_dir = self.scan_dir
        self.commit_strong = self.escape
        self.commit_until = now + (config.ESCAPE_DRIVE_TIME if self.escape else config.COMMIT_TIME)
        self.escape = False
        self.state = "FORWARD"
        self.turn_t0 = None
        self.err_s = self.prev_err = 0.0
        self.prev_t = None

    # ------------------------------------------------------------------
    def command(self, p, danger_close=False, stuck=False, dark=False):
        now = time.time()
        self.driving_forward = False
        self.motion = None

        # 0. Too dark to see: stop (never overridden)
        if dark:
            self.state = "DARK"
            self.turn_t0 = None
            return (0.0, 0.0)

        # 1. Person / pet / stairs: wait - but not forever for something that never moves
        if danger_close:
            if self.wait_t0 is None:
                self.wait_t0 = now
            if now - self.wait_t0 > config.WAIT_MAX_TIME:
                self.wait_override = True       # static: the planner steers around it
            if not self.wait_override:
                self.clear_until = now + config.PERSON_CLEAR_TIME
        else:
            self.wait_t0 = None
            self.wait_override = False
        if now < self.clear_until:
            self.state = "WAIT"
            self.turn_t0 = None
            return (0.0, 0.0)

        # 2. Gave up: rest, then try again from scratch
        if self.lost_since is not None:
            if now - self.lost_since < config.LOST_RETRY_TIME:
                self.state = "LOST"
                return (0.0, 0.0)
            self.lost_since = None
            self.state = "FORWARD"
            self.block_events.clear()
            self.scan_fail = 0

        # 3. Physically stuck: reverse along the path we came, then spin away
        if stuck and self.state != "RECOVER":
            self.state = "RECOVER"
            back = config.RECOVER_BACK_TIME if config.RECOVER_REVERSE else 0.0
            self.recover_back_until = now + back
            self.recover_until = now + back + config.RECOVER_TIME
            self.recover_dir = -self.last_dir
            self.turn_t0 = None
            self._note_block(now)               # repeated sticking -> escape mode
        if self.state == "RECOVER":
            if now < self.recover_back_until:
                v = -max(config.MIN_LEFT, config.MIN_RIGHT)
                return (v, v)
            if now < self.recover_until:
                out = self._spin(self.recover_dir, config.TURN_ON_MAX, now)
                self.motion = None              # don't run the stuck check on recovery
                return out
            self.state = "FORWARD"
            self.turn_t0 = None
            self.commit_dir, self.commit_until = self.recover_dir, now + config.COMMIT_TIME
            self.commit_strong = False

        # 4. Backing off before an escape spin
        if self.state == "BACKUP":
            if now < self.backup_until:
                v = -max(config.MIN_LEFT, config.MIN_RIGHT)
                return (v, v)
            self.state = "ESCAPE"
            self.scan_t0 = now
            self.scan_stop_until = now + config.STOP_PAUSE
            self.turn_t0 = None

        # 5. Blocked (or not clear enough yet while scanning): search for open space
        searching = self.state in ("SCAN", "ESCAPE")
        # judge the heading the planner actually chose (a doorway off to one side is a
        # fine way out even if straight ahead is a wall)
        go_clear = max(p["clearance"], p.get("path_clearance", 0.0))
        if searching:
            self.scan_best = max(self.scan_best, go_clear)
        # Exit threshold adapts to this room: never demand more space than the best
        # heading seen during this spin (the view can't show more than that).
        want = config.ESCAPE_CLEAR if self.escape else config.RESUME_RATIO
        need = max(config.RESUME_RATIO, min(want, 0.85 * self.scan_best))
        if p["blocked"] or p.get("target_x") is None or (searching and go_clear < need):
            if not searching:
                self._start_scan(p, now)
                if self.state == "BACKUP":
                    return (0.0, 0.0)
            if now - self.scan_t0 > config.SCAN_TIMEOUT:
                if self.scan_fail >= 3:          # tried both ways repeatedly: rest, retry
                    self.lost_since = now
                    self.state = "LOST"
                    return (0.0, 0.0)
                self.scan_fail += 1
                self.scan_dir = -self.scan_dir   # nothing this way, search the other way
                self.scan_t0 = now
                self.turn_t0 = None
            if now < self.scan_stop_until:
                return (0.0, 0.0)
            self.last_dir = self.scan_dir
            return self._spin(self.scan_dir, config.TURN_ON_MAX, now)

        if searching:
            self._end_scan(now)

        # 6. Normal driving
        if "angle_deg" in p:
            err = _clip(p["angle_deg"] / config.STEER_FULL_DEG, -1.0, 1.0)
        else:
            half = p["width"] / 2
            err = (p["target_x"] - half) / half

        committed = now < self.commit_until and self.commit_dir != 0
        if committed:   # just turned away from something: don't steer straight back into it
            err = self.commit_dir * max(err * self.commit_dir, -config.COMMIT_BACK)

        self.err_s = config.ERR_SMOOTH * self.err_s + (1 - config.ERR_SMOOTH) * err
        dt = 0.05 if self.prev_t is None else max(now - self.prev_t, 1e-3)
        d_err = _clip((self.err_s - self.prev_err) / dt * 0.05, -1.0, 1.0)
        self.prev_err, self.prev_t = self.err_s, now

        a = abs(self.err_s)
        direction = 1 if self.err_s > 0 else -1
        spin_enter = config.ESCAPE_SPIN_ENTER if (committed and self.commit_strong) \
            else config.SPIN_ENTER

        if a > spin_enter or (self.state == "SPIN" and a > config.SPIN_EXIT):
            self.state = "SPIN"
            self.last_dir = direction
            on = config.TURN_ON_MIN + (config.TURN_ON_MAX - config.TURN_ON_MIN) * min(a, 1.0)
            return self._spin(direction, on, now)

        self.state = "FORWARD"
        self.turn_t0 = None
        if a >= config.DEADBAND:
            self.last_dir = direction
        speed = p.get("speed", 1.0)
        if self.wait_override:                  # passing a static "person"/stairs: go slow
            speed = 0.0
        return self._drive(self.err_s, d_err, speed)
