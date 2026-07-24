"""
main.py
=======
CAT (differential-drive vehicle + 3-servo arm) laptop control software.

Pipeline:
    - Main thread   : camera capture, MediaPipe hand tracking, UI rendering,
                       keyboard handling. Runs at camera FPS (~30).
    - Voice thread   : SpeechRecognition background listener (Google Web
                       Speech API). Never blocks the video loop.
    - UDP thread     : pushes the latest shared state to the ESP32 at a
                        fixed rate, independent of camera FPS.

All tunables live in config.py. All pure math lives in mapping.py.

Run:
    python main.py
Keys:
    q  - quit
    c  - toggle connect/disconnect
    m  - toggle crawl/claw mode
    Up/Down arrows (or i/k as a reliable fallback) - upshift/downshift
Voice (must start with the wake word "cat"):
    "cat connect" / "cat disconnect"
    "cat upshift" / "cat downshift"
    "cat open claw" / "cat start crawl"
"""

import json
import socket
import threading
import time

import cv2
import mediapipe as mp

import config as cfg
import mapping


# =====================================================================
# Shared, thread-safe state
# =====================================================================
class SharedState:
    def __init__(self):
        self._lock = threading.Lock()

        self.running = True
        self.connected = False
        self.mode = "crawl"          # "crawl" | "claw"
        self.hand_visible = False

        # crawl
        self.base_index = cfg.BASE_DEFAULT_INDEX
        self.diff = 0
        self.left_pwm = 0
        self.right_pwm = 0

        # claw
        self.x_val = cfg.X_DISCRETE_VALUES["CENTER"]
        self.y_val = cfg.Y_CENTER_ANGLE
        self.z_val = cfg.Z_OPEN_ANGLE
        self.z_label = "release"

    # ---- generic getters/setters (all lock-protected) ----
    def get_mode(self):
        with self._lock:
            return self.mode

    def set_mode(self, mode: str):
        with self._lock:
            if mode in ("crawl", "claw"):
                self.mode = mode

    def get_connected(self):
        with self._lock:
            return self.connected

    def set_connected(self, value: bool):
        with self._lock:
            self.connected = value

    def get_base_index(self):
        with self._lock:
            return self.base_index

    def shift_base(self, direction: int):
        with self._lock:
            self.base_index = mapping.shift_index(
                self.base_index, direction, len(cfg.BASE_LEVELS)
            )

    def set_hand_visible(self, visible: bool):
        with self._lock:
            self.hand_visible = visible

    def set_crawl(self, diff: int, left: int, right: int):
        with self._lock:
            self.diff = diff
            self.left_pwm = left
            self.right_pwm = right

    def set_claw(self, x: int, y: int, z: int, z_label: str):
        with self._lock:
            self.x_val = x
            self.y_val = y
            self.z_val = z
            self.z_label = z_label

    def snapshot(self):
        """One consistent read of everything needed for UI + networking."""
        with self._lock:
            return {
                "running": self.running,
                "connected": self.connected,
                "mode": self.mode,
                "hand_visible": self.hand_visible,
                "base_index": self.base_index,
                "diff": self.diff,
                "left_pwm": self.left_pwm,
                "right_pwm": self.right_pwm,
                "x_val": self.x_val,
                "y_val": self.y_val,
                "z_val": self.z_val,
                "z_label": self.z_label,
            }


# =====================================================================
# UDP sender thread - decoupled from camera FPS
# =====================================================================
class UDPSender(threading.Thread):
    def __init__(self, state: SharedState):
        super().__init__(daemon=True)
        self.state = state
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._stop_event = threading.Event()

    def run(self):
        interval = 1.0 / cfg.UDP_SEND_HZ
        while not self._stop_event.is_set():
            snap = self.state.snapshot()
            if snap["connected"]:
                if snap["mode"] == "crawl":
                    payload = {"mode": "crawl", "l": snap["left_pwm"], "r": snap["right_pwm"]}
                else:
                    payload = {"mode": "claw", "x": snap["x_val"], "y": snap["y_val"], "z": snap["z_val"]}
                self._send(payload)
            time.sleep(interval)

    def _send(self, payload: dict):
        try:
            data = json.dumps(payload).encode("utf-8")
            self.sock.sendto(data, (cfg.ESP32_IP, cfg.ESP32_PORT))
        except OSError as e:
            print(f"[UDP] send failed: {e}")

    def stop(self):
        self._stop_event.set()
        self.sock.close()


# =====================================================================
# Voice control thread (SpeechRecognition, background listener)
# =====================================================================
class VoiceController:
    def __init__(self, state: SharedState):
        self.state = state
        self._stop_listening = None
        self._enabled = False

        try:
            import speech_recognition as sr
            self._sr = sr
            self.recognizer = sr.Recognizer()
            self.recognizer.energy_threshold = cfg.VOICE_ENERGY_THRESHOLD
            self.recognizer.pause_threshold = cfg.VOICE_PAUSE_THRESHOLD
            self.microphone = sr.Microphone()
            self._enabled = True
        except Exception as e:
            print(f"[VOICE] disabled - could not initialize microphone/recognizer: {e}")

    def start(self):
        if not self._enabled:
            return
        try:
            with self.microphone as source:
                self.recognizer.adjust_for_ambient_noise(
                    source, duration=cfg.VOICE_AMBIENT_CALIBRATION_S
                )
            self._stop_listening = self.recognizer.listen_in_background(
                self.microphone, self._callback,
                phrase_time_limit=cfg.VOICE_PHRASE_TIME_LIMIT_S,
            )
            print("[VOICE] listening for wake word:", cfg.WAKE_WORD)
        except Exception as e:
            print(f"[VOICE] failed to start: {e}")
            self._enabled = False

    def stop(self):
        if self._stop_listening is not None:
            self._stop_listening(wait_for_stop=False)

    def _callback(self, recognizer, audio):
        try:
            text = recognizer.recognize_google(audio).lower().strip()
        except Exception:
            # Covers UnknownValueError (no speech understood) and
            # RequestError (no internet / API issue) - just ignore and
            # keep listening, never crash the background thread.
            return
        self._handle_command(text)

    def _handle_command(self, text: str):
        if not text.startswith(cfg.WAKE_WORD):
            return
        cmd = text[len(cfg.WAKE_WORD):].strip()
        print(f"[VOICE] command: '{cmd}'")

        if cmd == "connect":
            self.state.set_connected(True)
        elif cmd == "disconnect":
            self.state.set_connected(False)
        elif cmd == "upshift":
            self.state.shift_base(+1)
        elif cmd == "downshift":
            self.state.shift_base(-1)
        elif cmd in ("open claw", "start claw"):
            self.state.set_mode("claw")
        elif cmd == "start crawl":
            self.state.set_mode("crawl")


# =====================================================================
# UI drawing
# =====================================================================
def zone_pixels(w: int, h: int):
    x0 = int(cfg.ACTIVE_ZONE_X_MIN * w)
    x1 = int(cfg.ACTIVE_ZONE_X_MAX * w)
    y0 = int(cfg.ACTIVE_ZONE_Y_MIN * h)
    y1 = int(cfg.ACTIVE_ZONE_Y_MAX * h)
    return x0, y0, x1, y1


def draw_landmark_point(frame, x_norm: float, y_norm: float, w: int, h: int):
    px, py = int(x_norm * w), int(y_norm * h)
    cv2.circle(frame, (px, py), 9, cfg.COLOR_LANDMARK_POINT, -1)
    cv2.circle(frame, (px, py), 9, (255, 255, 255), 2)


def draw_ui(frame, snap: dict):
    h, w = frame.shape[:2]
    x0, y0, x1, y1 = zone_pixels(w, h)

    cv2.rectangle(frame, (x0, y0), (x1, y1), cfg.COLOR_ACTIVE_ZONE, 2)

    conn_text = "status:conn" if snap["connected"] else "status:disc"
    conn_color = cfg.COLOR_TEXT_CONNECTED if snap["connected"] else cfg.COLOR_TEXT_DISCONNECTED
    cv2.putText(frame, conn_text, (w - 230, 30), cv2.FONT_HERSHEY_SIMPLEX,
                cfg.LABEL_FONT_SCALE + 0.1, conn_color, 2)

    if snap["mode"] == "crawl":
        _draw_crawl_ui(frame, snap, x0, y0, x1, y1, w)
    else:
        _draw_claw_ui(frame, snap, x0, y0, x1, y1, w)

    if not snap["hand_visible"]:
        cv2.putText(frame, "NO HAND DETECTED - safe defaults active",
                    (x0, y1 + cfg.SLIDER_MARGIN + cfg.SLIDER_THICKNESS + 55),
                    cv2.FONT_HERSHEY_SIMPLEX, cfg.HINT_FONT_SCALE,
                    cfg.COLOR_TEXT_DISCONNECTED, 1)


def _draw_crawl_ui(frame, snap, x0, y0, x1, y1, w):
    base_label = cfg.BASE_LABELS[snap["base_index"]]
    cv2.putText(frame, f"car status: {base_label}", (20, 30),
                cv2.FONT_HERSHEY_SIMPLEX, cfg.LABEL_FONT_SCALE, cfg.COLOR_TEXT, 2)
    cv2.putText(frame, "CAT - CRAWL MODE", (w // 2 - 160, 30),
                cv2.FONT_HERSHEY_SIMPLEX, cfg.TITLE_FONT_SCALE, cfg.COLOR_TEXT, 2)
    cv2.putText(frame, f"L:{snap['left_pwm']}  R:{snap['right_pwm']}  diff:{snap['diff']}",
                (20, y1 + 20), cv2.FONT_HERSHEY_SIMPLEX, cfg.HINT_FONT_SCALE, cfg.COLOR_TEXT, 1)

    slider_y = y1 + cfg.SLIDER_MARGIN + 20
    slider_h = cfg.SLIDER_THICKNESS
    cv2.rectangle(frame, (x0, slider_y), (x1, slider_y + slider_h), cfg.COLOR_SLIDER_TRACK, -1)

    max_diff = cfg.DIFF_LEVELS[-1]
    frac = snap["diff"] / max_diff
    cx = int((x0 + x1) / 2 + frac * ((x1 - x0) / 2))
    cy = slider_y + slider_h // 2
    cv2.circle(frame, (cx, cy), slider_h // 2 - 3, cfg.COLOR_SLIDER_PUCK, -1)
    # center tick mark for reference
    mid_x = (x0 + x1) // 2
    cv2.line(frame, (mid_x, slider_y), (mid_x, slider_y + slider_h), (80, 80, 80), 1)


def _draw_claw_ui(frame, snap, x0, y0, x1, y1, w):
    cv2.putText(frame, f"z: {snap['z_label']}", (20, 30),
                cv2.FONT_HERSHEY_SIMPLEX, cfg.LABEL_FONT_SCALE, cfg.COLOR_TEXT, 2)
    cv2.putText(frame, "cat-claw mode", (w // 2 - 140, 30),
                cv2.FONT_HERSHEY_SIMPLEX, cfg.TITLE_FONT_SCALE, cfg.COLOR_TEXT, 2)
    cv2.putText(frame, f"x:{snap['x_val']}  y:{snap['y_val']}", (20, y0 - 12),
                cv2.FONT_HERSHEY_SIMPLEX, cfg.HINT_FONT_SCALE, cfg.COLOR_TEXT, 1)

    # central crosshair = (x:90, y:90) reference, explicitly rendered per spec
    cx_center, cy_center = (x0 + x1) // 2, (y0 + y1) // 2
    cv2.line(frame, (cx_center, y0), (cx_center, y1), cfg.COLOR_CROSSHAIR, 1)
    cv2.line(frame, (x0, cy_center), (x1, cy_center), cfg.COLOR_CROSSHAIR, 1)

    # left vertical slider -> Y (continuous 0-180)
    vx0 = x0 - cfg.SLIDER_MARGIN - cfg.SLIDER_THICKNESS
    vx1 = x0 - cfg.SLIDER_MARGIN
    vx0, vx1 = max(vx0, 2), max(vx1, 2 + cfg.SLIDER_THICKNESS)
    cv2.rectangle(frame, (vx0, y0), (vx1, y1), cfg.COLOR_SLIDER_TRACK, -1)
    frac_y = (cfg.Y_MAX_ANGLE - snap["y_val"]) / (cfg.Y_MAX_ANGLE - cfg.Y_MIN_ANGLE)
    py = int(y0 + frac_y * (y1 - y0))
    cv2.circle(frame, ((vx0 + vx1) // 2, py), (vx1 - vx0) // 2 - 3, cfg.COLOR_SLIDER_PUCK, -1)

    # bottom horizontal slider -> X (discrete 60/90/120)
    slider_y = y1 + cfg.SLIDER_MARGIN + 20
    slider_h = cfg.SLIDER_THICKNESS
    cv2.rectangle(frame, (x0, slider_y), (x1, slider_y + slider_h), cfg.COLOR_SLIDER_TRACK, -1)
    span = cfg.X_DISCRETE_VALUES["RIGHT"] - cfg.X_DISCRETE_VALUES["CENTER"]
    frac_x = (snap["x_val"] - cfg.X_DISCRETE_VALUES["CENTER"]) / span
    px = int((x0 + x1) / 2 + frac_x * ((x1 - x0) / 2))
    cv2.circle(frame, (px, slider_y + slider_h // 2), slider_h // 2 - 3, cfg.COLOR_SLIDER_PUCK, -1)
    mid_x = (x0 + x1) // 2
    cv2.line(frame, (mid_x, slider_y), (mid_x, slider_y + slider_h), (80, 80, 80), 1)


# =====================================================================
# Keyboard handling
# =====================================================================
def handle_key(key: int, state: SharedState):
    if key == -1:
        return
    if key in cfg.ARROW_UP_CODES:
        state.shift_base(+1)
        return
    if key in cfg.ARROW_DOWN_CODES:
        state.shift_base(-1)
        return

    k = key & 0xFF
    if k == cfg.KEY_TOGGLE_CONNECT:
        state.set_connected(not state.get_connected())
    elif k == cfg.KEY_TOGGLE_MODE:
        state.set_mode("claw" if state.get_mode() == "crawl" else "crawl")
    elif k == cfg.KEY_UPSHIFT_FALLBACK:
        state.shift_base(+1)
    elif k == cfg.KEY_DOWNSHIFT_FALLBACK:
        state.shift_base(-1)


# =====================================================================
# Main
# =====================================================================
def main():
    state = SharedState()

    udp_sender = UDPSender(state)
    udp_sender.start()

    voice = VoiceController(state)
    voice.start()

    mp_hands = mp.solutions.hands
    hands = mp_hands.Hands(
        max_num_hands=cfg.MAX_NUM_HANDS,
        model_complexity=cfg.MODEL_COMPLEXITY,
        min_detection_confidence=cfg.MIN_DETECTION_CONFIDENCE,
        min_tracking_confidence=cfg.MIN_TRACKING_CONFIDENCE,
    )

    cap = cv2.VideoCapture(cfg.CAMERA_INDEX)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.FRAME_W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.FRAME_H)
    cap.set(cv2.CAP_PROP_FPS, cfg.TARGET_FPS)

    if not cap.isOpened():
        print("[ERROR] Could not open camera. Check CAMERA_INDEX in config.py")
        return

    smoothed_x = None
    smoothed_y = None

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("[ERROR] camera read failed")
                break

            frame = cv2.flip(frame, 1)
            h, w = frame.shape[:2]

            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            rgb.flags.writeable = False
            results = hands.process(rgb)

            landmark_points = None
            hand_visible = False
            if results.multi_hand_landmarks:
                hand_landmarks = results.multi_hand_landmarks[0]
                landmark_points = {i: (lm.x, lm.y) for i, lm in enumerate(hand_landmarks.landmark)}
                hand_visible = True

            state.set_hand_visible(hand_visible)
            mode = state.get_mode()

            if mode == "crawl":
                if hand_visible:
                    tip_x, tip_y = landmark_points[cfg.INDEX_FINGER_TIP]
                    smoothed_x = tip_x if smoothed_x is None else (
                        smoothed_x + (tip_x - smoothed_x) * cfg.LANDMARK_SMOOTHING
                    )
                    diff = mapping.compute_diff(
                        smoothed_x, cfg.ACTIVE_ZONE_X_MIN, cfg.ACTIVE_ZONE_X_MAX,
                        cfg.DIFF_LEVELS, cfg.DIFF_DEADZONE_FRACTION,
                    )
                    base = cfg.BASE_LEVELS[state.get_base_index()]
                    left, right = mapping.compute_left_right(base, diff, cfg.MOTOR_PWM_LIMIT)
                    state.set_crawl(diff, left, right)
                    draw_landmark_point(frame, tip_x, tip_y, w, h)
                else:
                    smoothed_x = None
                    state.set_crawl(0, cfg.CRAWL_FAILSAFE["l"], cfg.CRAWL_FAILSAFE["r"])

            else:  # claw mode
                if hand_visible:
                    ref_x, ref_y = landmark_points[cfg.MIDDLE_FINGER_MCP]
                    smoothed_x = ref_x if smoothed_x is None else (
                        smoothed_x + (ref_x - smoothed_x) * cfg.LANDMARK_SMOOTHING
                    )
                    smoothed_y = ref_y if smoothed_y is None else (
                        smoothed_y + (ref_y - smoothed_y) * cfg.LANDMARK_SMOOTHING
                    )
                    x_val = mapping.compute_x_discrete(
                        smoothed_x, cfg.ACTIVE_ZONE_X_MIN, cfg.ACTIVE_ZONE_X_MAX,
                        cfg.X_DISCRETE_VALUES, cfg.X_DEADZONE_FRACTION, cfg.X_SIDE_TRIGGER_FRACTION,
                    )
                    y_val = mapping.compute_y_continuous(
                        smoothed_y, cfg.ACTIVE_ZONE_Y_MIN, cfg.ACTIVE_ZONE_Y_MAX,
                        cfg.Y_MIN_ANGLE, cfg.Y_MAX_ANGLE,
                    )
                    closed = mapping.is_fist_closed(
                        landmark_points, cfg.FIST_FINGER_PAIRS, cfg.FIST_CURL_THRESHOLD_COUNT
                    )
                    z_val = cfg.Z_CLOSE_ANGLE if closed else cfg.Z_OPEN_ANGLE
                    z_label = "grab" if closed else "release"
                    state.set_claw(x_val, y_val, z_val, z_label)
                    draw_landmark_point(frame, ref_x, ref_y, w, h)
                else:
                    smoothed_x = None
                    smoothed_y = None
                    state.set_claw(
                        cfg.CLAW_FAILSAFE["x"], cfg.CLAW_FAILSAFE["y"],
                        cfg.CLAW_FAILSAFE["z"], "release",
                    )

            draw_ui(frame, state.snapshot())
            cv2.imshow("CAT Control", frame)

            key = cv2.waitKeyEx(1)
            if key != -1:
                if (key & 0xFF) == cfg.KEY_QUIT:
                    break
                handle_key(key, state)

    finally:
        udp_sender.stop()
        voice.stop()
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
