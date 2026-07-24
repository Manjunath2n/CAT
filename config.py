"""
config.py
=========
Single source of truth for every tunable value used by the CAT control
software. Nothing in main.py / mapping.py should contain a "magic number" -
if you need to retune the robot's feel, this is the only file you should
have to touch.
"""

# =====================================================================
# NETWORK  (laptop <-> ESP32, both on the same hotspot/WiFi network)
# =====================================================================
ESP32_IP = "192.168.137.50"      # <-- set this to your ESP32's actual IP
ESP32_PORT = 4210                # must match UDP_PORT in the .ino firmware
UDP_SEND_HZ = 20                 # how often we push state to the ESP32
UDP_SOCKET_TIMEOUT_S = 0.5

# =====================================================================
# CAMERA
# =====================================================================
CAMERA_INDEX = 0
FRAME_W = 1600
FRAME_H = 900
TARGET_FPS = 20

# =====================================================================
# MEDIAPIPE HANDS
# =====================================================================
MAX_NUM_HANDS = 1
MIN_DETECTION_CONFIDENCE = 0.65
MIN_TRACKING_CONFIDENCE = 0.65
MODEL_COMPLEXITY = 1                 # 0 = fastest / 1 = balanced accuracy+speed

# Landmark indices (MediaPipe Hands topology)
INDEX_FINGER_TIP = 8
MIDDLE_FINGER_MCP = 9                # "point 9" - bottom of middle finger

# (tip, pip) landmark index pairs used for the open/closed fist heuristic.
# A finger counts as "curled" when its tip is below (image-y greater than)
# its own PIP joint.
FIST_FINGER_PAIRS = [(8, 6), (12, 10), (16, 14), (20, 18)]
FIST_CURL_THRESHOLD_COUNT = 3        # >= this many curled fingers = closed fist

# Exponential moving-average smoothing factor applied to tracked landmark
# coordinates (0 = no smoothing/very jittery, 1 = instant/no smoothing benefit).
LANDMARK_SMOOTHING = 0.35

# =====================================================================
# ACTIVE ZONE  (normalized 0..1 coordinates of the camera frame)
# This is the "blue box" both interfaces show. All hand tracking outside
# this box is clamped to the nearest edge before being mapped to a value.
# =====================================================================
ACTIVE_ZONE_X_MIN = 0.30
ACTIVE_ZONE_X_MAX = 0.97
ACTIVE_ZONE_Y_MIN = 0.15
ACTIVE_ZONE_Y_MAX = 0.85

# =====================================================================
# CRAWL MODE
# =====================================================================
# Discrete base ("gear") levels, ordered, cycled with upshift/downshift.
BASE_LEVELS = [-100, 0, 100, 200, 255]
BASE_LABELS = ["R", "N", "L1", "L2", "L3"]     # shown top-left as "car status"
BASE_DEFAULT_INDEX = 1                          # start in "N"

# Discrete |diff| magnitude steps. Index 0 is used the moment the hand
# leaves the center dead-zone; each successive bin (equally spaced across
# the remaining active-zone half-width) maps to the next, larger value -
# giving an exponential feel without requiring literal exponential math.
DIFF_LEVELS = [10, 20, 40, 80, 160, 255]

# Fraction of the active-zone HALF-WIDTH reserved as a dead-zone around the
# center (diff = 0). Larger => more room for shaky hands before any turn
# is registered. This is the "extra space between 10 and -10" from spec.
DIFF_DEADZONE_FRACTION = 0.14

# left/right PWM are signed: sign = direction (fwd/rev), magnitude = PWM 0-255.
# This lets the "R" gear (base = -100) actually drive the motors in reverse,
# and still supports differential turning while reversing.
MOTOR_PWM_LIMIT = 255

# =====================================================================
# CLAW MODE
# =====================================================================
X_DISCRETE_VALUES = {"CENTER": 90, "LEFT": 60, "RIGHT": 120}

# Dead-zone (holds CENTER) and the trigger threshold (fraction of active
# zone half-width) beyond which the full LEFT/RIGHT value is issued. The
# gap between the two creates the "clear space between triggers" from spec.
X_DEADZONE_FRACTION = 0.15
X_SIDE_TRIGGER_FRACTION = 0.55

Y_MIN_ANGLE = 0
Y_MAX_ANGLE = 180
Y_CENTER_ANGLE = 90                  # physical center of the box => 90 deg

Z_OPEN_ANGLE = 90                    # open fist  -> release
Z_CLOSE_ANGLE = 0                    # closed fist -> grab

# =====================================================================
# FAILSAFE DEFAULTS  (used the instant the hand leaves the frame)
# =====================================================================
CRAWL_FAILSAFE = {"l": 0, "r": 0}
CLAW_FAILSAFE = {"x": X_DISCRETE_VALUES["CENTER"], "y": Y_CENTER_ANGLE, "z": Z_OPEN_ANGLE}

# =====================================================================
# VOICE CONTROL  (SpeechRecognition, Google Web Speech backend = "online")
# =====================================================================
WAKE_WORD = "cat"                    # command only actioned if it starts with this
VOICE_ENERGY_THRESHOLD = 300
VOICE_PAUSE_THRESHOLD = 0.5
VOICE_PHRASE_TIME_LIMIT_S = 3
VOICE_AMBIENT_CALIBRATION_S = 1.0

# =====================================================================
# KEYBOARD
# =====================================================================
KEY_QUIT = ord('q')
KEY_TOGGLE_CONNECT = ord('c')
KEY_TOGGLE_MODE = ord('m')

# Arrow-key raw codes returned by cv2.waitKeyEx() differ per OS. We match
# against all known codes AND provide reliable letter-key fallbacks, since
# arrow-key codes are notoriously inconsistent across OpenCV builds.
ARROW_UP_CODES = {2490368, 65362, 63232, 0x260000}      
ARROW_DOWN_CODES = {2621440, 65364, 63233, 0x280000}
KEY_UPSHIFT_FALLBACK = ord('i')      # reliable fallback for "up arrow"
KEY_DOWNSHIFT_FALLBACK = ord('k')    # reliable fallback for "down arrow"

# =====================================================================
# UI - COLORS (BGR, OpenCV convention) & LAYOUT
# =====================================================================
COLOR_ACTIVE_ZONE = (255, 200, 0)        # blue box
COLOR_TEXT = (60, 60, 60)
COLOR_TEXT_CONNECTED = (0, 150, 0)
COLOR_TEXT_DISCONNECTED = (0, 0, 200)
COLOR_SLIDER_TRACK = (110, 110, 110)
COLOR_SLIDER_PUCK = (230, 230, 230)
COLOR_LANDMARK_POINT = (0, 140, 255)
COLOR_CROSSHAIR = (0, 0, 180)
COLOR_BACKGROUND_HINT = (200, 200, 200)

FONT = 0  # cv2.FONT_HERSHEY_SIMPLEX (kept as int to avoid importing cv2 here)
TITLE_FONT_SCALE = 0.8
LABEL_FONT_SCALE = 0.6
HINT_FONT_SCALE = 0.5

SLIDER_THICKNESS = 34
SLIDER_MARGIN = 14
