# ===================== CAMERA =====================
CAMERA_INDEX = 2            # robot USB camera (0 = laptop webcam)
CAMERA_W = 1280             # capture mode requested from the camera (wide = 16:9)
CAMERA_H = 720              # (falls back to the nearest mode the camera supports)
FRAME_W = 384               # working width; height is set automatically from the
FRAME_H = 216               # camera's real aspect ratio (no stretching)

# ===================== SERIAL (ESP32 over USB) =====================
SERIAL_PORT = None          # None = auto-detect, or e.g. "/dev/ttyUSB0"
BAUD = 115200
INVERT_LEFT = False         # flip if a wheel spins the wrong way
INVERT_RIGHT = False

# ===================== MODEL =====================
MODEL_NAME = "nvidia/segformer-b0-finetuned-ade-512-512"   # b2 = more accurate, needs a GPU
MODEL_INPUT_W = 576         # height auto-matched to the camera aspect (multiple of 32)
MODEL_INPUT_H = 320

# ===================== LABELS (ADE20K first-word names) =====================
FLOOR_LABELS = {"floor", "rug"}

# WAIT labels: robot STOPS and waits while one of these is close ahead.
WAIT_LABELS = {"person", "animal", "stairs", "stairway", "step", "escalator"}

# Obstacle labels: only AVOIDED by the planner (never cause a full stop).
OBSTACLE_LABELS = {
    "chair", "armchair", "swivel chair", "sofa", "bench", "stool", "ottoman",
    "table", "desk", "bed", "cabinet", "chest of drawers", "wardrobe",
    "bookcase", "shelf", "buffet", "counter", "kitchen island", "pool table",
    "refrigerator", "washer", "oven", "stove", "dishwasher", "bathtub",
    "toilet", "sink", "fireplace", "radiator", "television receiver",
    "box", "basket", "ashcan", "barrel", "bag", "ball", "plant", "pot", "bicycle",
    "column", "railing", "bannister",
}
DANGER_LABELS = WAIT_LABELS | OBSTACLE_LABELS   # everything removed from the walkable area
# "wall" is not listed: the planner's floor-ahead check handles walls.

# ===================== PERCEPTION =====================
TEMPORAL_ALPHA = 0.6        # higher = faster response, more flicker
FLOOR_THRESH = 0.5
DANGER_THRESH = 0.4
MORPH_KERNEL = 5
KEEP_LARGEST_FLOOR = True

# Plain-floor assist: learn the floor colour from what the model is SURE is floor right in
# front of the robot, then also accept similar-coloured pixels (never walls/obstacles).
# This stops a featureless floor from flickering into fake obstacles.
FLOOR_COLOR_ASSIST = True
FLOOR_COLOR_THRESH = 14.0   # Lab colour distance; raise if floor has patches missing, lower if it leaks onto walls
FLOOR_SEED_CONF = 0.8       # model confidence needed to learn colour from a pixel
FLOOR_SEED_ROWS = 0.30      # bottom fraction of the image used for learning
COLOR_UP_MARGIN = 0.02      # colour floor may reach this far above the model's floor edge
COLOR_SIDE_SPREAD = 0.08    # ...and spread sideways this much (fraction of width)
FLOOR_COLOR_K = 4           # how many floor colours to remember (wood grain, tiles, two-tone)

# Object-on-floor check: model says "floor" but colour is unlike every floor colour
# -> obstacle (shoes, cables, boxes the model misses). Magenta in the debug view.
FLOOR_ANOMALY = True
ANOMALY_CHROMA = 22.0       # colour difference to count as "not floor" (raise if false obstacles)
ANOMALY_LIGHT = 70.0        # brightness difference (high: shadows/reflections are tolerated)
ANOMALY_MIN_AREA = 0.004    # ignore blobs smaller than this fraction of the image
TURN_ALPHA = 0.9            # temporal smoothing while spinning (less ghosting)

ROI_TOP = 0.45              # WAIT check looks at the robot's path: below this row,
                            # as wide as the robot (see ROBOT_WIDTH_FRAC)
DANGER_CLOSE_RATIO = 0.12   # WAIT-label pixels in ROI that turn WAIT on
DANGER_CLEAR_RATIO = 0.06   # ...and off again
DANGER_CONFIRM_FRAMES = 3
DANGER_MARGIN_FRAC = 0.02   # obstacle dilation before planning (fraction of width)
DARK_LEVEL = 30             # mean brightness below this = too dark, stop
DARK_FRAMES = 8             # ...for this many frames in a row (ignores camera start-up)

# ===================== PLANNER =====================
# --- camera geometry (the wide lens: set these for YOUR camera) ---
CAM_HFOV_DEG = 90.0         # horizontal field of view. Typical: 70 normal, 90 wide, 120 very wide
ROBOT_WIDTH_FRAC = 0.30     # fraction of image width the robot's body covers at the bottom
                            # edge. Wider lens = smaller number. Tune so the green path
                            # band in the debug view matches the robot's real width.
CLEARANCE_FRAC = 0.05       # safety margin each side of the robot (fraction of width)
SMOOTH_FRAC = 0.03          # column smoothing (fraction of width)
MIN_FREE_RATIO = 0.25
MIN_CORRIDOR_RATIO = 0.15
STOP_RATIO = 0.25  # path clearance below this = blocked
RESUME_MARGIN = 0.08  # must reach STOP_RATIO + this to unblock
RESUME_FRAMES = 3

PLAN_WIDTH = 160
FAR_CLEARANCE_SCALE = 0.5
NEAR_ROW_RATIO = 0.6
CONSISTENCY_WEIGHT = 0.3
TARGET_ALPHA = 0.5
PATH_HALF_WIDTH = 0.08
SLOW_RATIO = 0.6            # path clearance below this = slow down

# Optional metric mode: uncomment ALL after measuring your camera
# CAM_HEIGHT_M = 0.5
# CAM_PITCH_DEG = 20.0
# CAM_VFOV_DEG = 50.0
# MAX_RANGE_M = 5.0
# STOP_DIST_M = 0.8

# ===================== CONTROLLER (NORMALIZED -1.0 .. +1.0) =====================
# A value is a FRACTION OF THAT WHEEL'S tuned max PWM (set in the ESP32 sketch:
# LEFT_FWD_PWM / RIGHT_FWD_PWM / *_TURN_PWM). Equal values = equal ground speed.
BASE_SPEED = 0.85           # cruise speed with a clear path
MIN_LEFT = 0.60             # below this the left motor stalls (tune)
MIN_RIGHT = 0.60            # below this the right motor stalls (tune)
MAX_CMD = 1.0               # hard speed cap
TURN_SPEED = 1.0            # in-place spin (1.0 = your tuned TURN_PWM)

STEER_FULL_DEG = 40.0       # target angle that counts as "full" steering error (1.0)
KP = 0.45                   # steering gain (error -1..1 -> wheel difference)
KD = 0.10                   # damping
ERR_SMOOTH = 0.5            # 0..1, higher = smoother but slower to react
DEADBAND = 0.08             # |error| below this = drive dead straight

SPIN_ENTER = 0.65           # error above this = spin in place
SPIN_EXIT = 0.30            # ...until error drops below this
TURN_ON_MIN = 0.10          # spin pulse length, small error (s)
TURN_ON_MAX = 0.25          # spin pulse length, large error (s)
TURN_OFF = 0.20             # pause between pulses so the camera catches up (s)

STOP_PAUSE = 0.30           # stop this long before scanning when blocked (s)
RESUME_RATIO = 0.35  # clearance needed to END a scan (well above the stop level,
                            # so it doesn't drive off and get blocked again at once)
SCAN_TIMEOUT = 8.0          # one scan direction gives up after this (s), then flips
SCAN_REPEAT_WINDOW = 6.0    # blocked again within this time = wrong direction
RECOVER_TIME = 0.8          # spin time when stuck
RECOVER_REVERSE = True      # when stuck, first reverse along the path just driven
RECOVER_BACK_TIME = 0.6     # seconds of reversing
COMMIT_TIME = 1.5           # after a scan, keep away from the side we turned from (s)
COMMIT_BACK = 0.15          # ...allowing only this much steering back toward it

# ---- cluttered / rugged-area escape ----
ESCAPE_EVENTS = 3           # this many blocks...
ESCAPE_WINDOW = 20.0        # ...within this many seconds = "trapped", escape mode
ESCAPE_CLEAR = 0.50  # escape spin ends only when this much space is open
ESCAPE_DRIVE_TIME = 2.5     # then commit to driving out for this long (s)
ESCAPE_SPIN_ENTER = 0.90    # while committed, only spin for very large errors
ALLOW_REVERSE = False       # True = back off briefly before escaping (no rear camera!)
BACKUP_TIME = 0.5           # seconds of reversing if ALLOW_REVERSE
LOST_RETRY_TIME = 6.0       # after giving up, wait this long then try again (s)

PERSON_CLEAR_TIME = 1.0     # must stay clear this long before moving again (s)
WAIT_MAX_TIME = 8.0         # a "person" that doesn't move for this long is treated as a
                            # static obstacle and passed slowly (e.g. coat on a chair)

STUCK_TIME = 2.0            # seconds of forward driving before checking
STUCK_DIFF = 4.0            # change at textured pixels below this = stuck while driving
STUCK_TURN_TIME = 2.5       # seconds of spinning before checking
STUCK_TURN_DIFF = 6.0       # spinning should change the view a lot
STUCK_EDGE = 25.0           # what counts as a textured pixel
