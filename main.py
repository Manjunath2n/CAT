import json
import queue
import socket
import threading
import time

import cv2
import mediapipe as mp

import config as cfg
import mapping


class SharedState:
    def __init__(self):
        self._lock = threading.Lock()

        self.connect_intent = False
        self.last_ack_time = 0.0
        self.mode = "crawl"
        self.hand_visible = False

        self.base_index = cfg.SPEED_DEFAULT_INDEX
        self.diff = 0
        self.left_pwm = 0
        self.right_pwm = 0
        self.direction_forward = True
        self.clutch_active = False

        self.x_val = cfg.ROTATE_ANGLES["CENTER"]
        self.y_val = cfg.LIFT_CENTER_ANGLE
        self.grab = False
        self.z_label = "release"

        self.wake_active = False

    def get_mode(self):
        with self._lock:
            return self.mode

    def request_mode(self, mode: str) -> bool:
        """Mode changes are only allowed while in Neutral (safety)."""
        with self._lock:
            if mode not in ("crawl", "claw"):
                return False
            if mode == self.mode:
                return True
            if cfg.SPEED_LEVELS[self.base_index] != 0:
                print("[safety] switch to N before changing mode")
                return False
            self.mode = mode
            return True

    def get_connect_intent(self):
        with self._lock:
            return self.connect_intent

    def set_connect_intent(self, value: bool):
        with self._lock:
            self.connect_intent = value

    def mark_link_alive(self):
        with self._lock:
            self.last_ack_time = time.time()

    def get_base_index(self):
        with self._lock:
            return self.base_index

    def shift_base(self, direction: int):
        """Gear only ever changes while actually driving - never while the
        arm is in use, regardless of what triggered the shift request."""
        with self._lock:
            if self.mode != "crawl":
                return
            self.base_index = mapping.shift_index(self.base_index, direction, len(cfg.SPEED_LEVELS))

    def set_hand_visible(self, visible: bool):
        with self._lock:
            self.hand_visible = visible

    def set_crawl(self, diff, left, right, direction_forward, clutch_active):
        with self._lock:
            self.diff = diff
            self.left_pwm = left
            self.right_pwm = right
            self.direction_forward = direction_forward
            self.clutch_active = clutch_active

    def set_claw(self, x, y, grab, z_label):
        with self._lock:
            self.x_val = x
            self.y_val = y
            self.grab = grab
            self.z_label = z_label

    def set_wake_active(self, active: bool):
        with self._lock:
            self.wake_active = active

    def snapshot(self):
        with self._lock:
            link_alive = (time.time() - self.last_ack_time) <= cfg.LINK_TIMEOUT_S
            return {
                "connect_intent": self.connect_intent,
                "link_alive": link_alive,
                "connected": self.connect_intent and link_alive,
                "mode": self.mode, "hand_visible": self.hand_visible,
                "base_index": self.base_index, "diff": self.diff,
                "left_pwm": self.left_pwm, "right_pwm": self.right_pwm,
                "direction_forward": self.direction_forward, "clutch_active": self.clutch_active,
                "x_val": self.x_val, "y_val": self.y_val, "grab": self.grab, "z_label": self.z_label,
                "wake_active": self.wake_active,
            }


class UDPSender(threading.Thread):
    """Sends the 8-digit MDXXXYYY packet, decoupled from camera FPS. Also
    runs a receiver thread on the same socket: any reply from the ESP32
    (it acks every valid packet it parses) marks the link as actually
    alive, which is what the UI's connected/offline status reflects -
    not just whether the user asked to connect."""

    def __init__(self, state: SharedState):
        super().__init__(daemon=True)
        self.state = state
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(cfg.NETWORK_TIMEOUT_S)
        self._stop_event = threading.Event()
        self._receiver_thread = threading.Thread(target=self._receive_loop, daemon=True)

    def start(self):
        super().start()
        self._receiver_thread.start()

    def run(self):
        interval = 1.0 / cfg.COMMAND_RATE_HZ
        while not self._stop_event.is_set():
            snap = self.state.snapshot()
            if snap["connect_intent"]:
                self._send(self._build_packet(snap))
            time.sleep(interval)

    def _receive_loop(self):
        while not self._stop_event.is_set():
            try:
                self.sock.recvfrom(64)
                self.state.mark_link_alive()
            except socket.timeout:
                continue
            except OSError:
                break

    @staticmethod
    def _build_packet(snap: dict) -> str:
        if snap["mode"] == "crawl":
            return mapping.build_packet(0, 1 if snap["direction_forward"] else 0,
                                         snap["left_pwm"], snap["right_pwm"])
        return mapping.build_packet(1, 1 if snap["grab"] else 0, snap["x_val"], snap["y_val"])

    def _send(self, packet: str):
        try:
            self.sock.sendto(packet.encode("ascii"), (cfg.ROBOT_IP, cfg.ROBOT_PORT))
        except OSError as e:
            print(f"[udp] send failed: {e}")

    def stop(self):
        self._stop_event.set()
        self.sock.close()


class VoiceController:
    """Offline wake-word + fixed-grammar command recognition via Vosk.

    The grammar is rebuilt per current mode (config.ALLOWED_VOICE_ACTIONS),
    so e.g. claw mode only ever recognizes the command to leave claw mode -
    nothing else can be heard, let alone executed, while the arm is active.
    Every recognized action is also re-checked against the allowed list
    before it's triggered, as a second, independent safety layer.
    """

    def __init__(self, state: SharedState):
        self.state = state
        self._enabled = False
        self._stop_event = threading.Event()
        self._audio_queue = queue.Queue()
        self._stream = None
        self._thread = None
        self._recognizer_lock = threading.Lock()
        self._current_mode = "crawl"

        try:
            import sounddevice as sd
            from vosk import Model, KaldiRecognizer
            self._sd = sd

            self.model = Model(cfg.VOICE_MODEL_PATH)
            grammar = json.dumps(mapping.build_voice_grammar(
                cfg.WAKE_WORD, cfg.VOICE_COMMANDS, cfg.ALLOWED_VOICE_ACTIONS[self._current_mode]))
            self.recognizer = KaldiRecognizer(self.model, cfg.VOICE_SAMPLE_RATE, grammar)
            self.recognizer.SetWords(True)
            self._enabled = True
        except Exception as e:
            print(f"[voice] disabled - {e}")

    def start(self):
        if not self._enabled:
            return
        try:
            self._stream = self._sd.RawInputStream(
                samplerate=cfg.VOICE_SAMPLE_RATE, blocksize=4000,
                dtype="int16", channels=1, callback=self._audio_callback,
            )
            self._stream.start()
            self._thread = threading.Thread(target=self._recognize_loop, daemon=True)
            self._thread.start()
            print("[voice] listening (wake word:", cfg.WAKE_WORD, ")")
        except Exception as e:
            print(f"[voice] failed to start - {e}")
            self._enabled = False

    def stop(self):
        self._stop_event.set()
        if self._stream is not None:
            self._stream.stop()
            self._stream.close()

    def set_mode_context(self, mode: str):
        """Swap the active grammar when the vehicle's mode changes."""
        if not self._enabled or mode == self._current_mode:
            return
        allowed = cfg.ALLOWED_VOICE_ACTIONS.get(mode, [])
        grammar = json.dumps(mapping.build_voice_grammar(cfg.WAKE_WORD, cfg.VOICE_COMMANDS, allowed))
        with self._recognizer_lock:
            self.recognizer.SetGrammar(grammar)
            self._current_mode = mode

    def _audio_callback(self, indata, frames, time_info, status):
        self._audio_queue.put(bytes(indata))

    def _recognize_loop(self):
        while not self._stop_event.is_set():
            try:
                data = self._audio_queue.get(timeout=0.5)
            except queue.Empty:
                continue
            with self._recognizer_lock:
                is_final = self.recognizer.AcceptWaveform(data)
                result = json.loads(self.recognizer.Result()) if is_final else None
                partial = None if is_final else json.loads(self.recognizer.PartialResult())
                mode_at_decode = self._current_mode

            if partial is not None:
                self._handle_partial(partial)
            else:
                self._handle_final(result, mode_at_decode)

    def _handle_partial(self, partial: dict):
        text = partial.get("partial", "").strip()
        heard_wake_word = bool(text.split()) and text.split()[0] == cfg.WAKE_WORD
        self.state.set_wake_active(heard_wake_word)

    def _handle_final(self, result: dict, mode_at_decode: str):
        text = result.get("text", "").strip()
        self.state.set_wake_active(False)
        if not text:
            return
        if not mapping.wake_word_confidence_ok(result.get("result", []), cfg.WAKE_WORD, cfg.WAKE_WORD_CONFIDENCE):
            return
        action = mapping.match_voice_command(text, cfg.WAKE_WORD, cfg.VOICE_COMMANDS)
        if action and action in cfg.ALLOWED_VOICE_ACTIONS.get(mode_at_decode, []):
            self._trigger(action)

    def _trigger(self, action: str):
        print(f"[voice] {action}")
        if action == "CONNECT":
            self.state.set_connect_intent(True)
        elif action == "DISCONNECT":
            self.state.set_connect_intent(False)
        elif action == "UPSHIFT":
            self.state.shift_base(+1)
        elif action == "DOWNSHIFT":
            self.state.shift_base(-1)
        elif action == "CLAW_MODE":
            self.state.request_mode("claw")
        elif action == "CRAWL_MODE":
            self.state.request_mode("crawl")


def zone_pixels(w: int, h: int):
    x0 = int(cfg.BOX_LEFT * w)
    x1 = max(int(cfg.BOX_RIGHT * w), x0 + 1)
    y0 = int(cfg.BOX_TOP * h)
    y1 = max(int(cfg.BOX_BOTTOM * h), y0 + 1)
    return x0, y0, x1, y1


def draw_panel(frame, x0, y0, x1, y1, color, alpha):
    roi = frame[y0:y1, x0:x1]
    overlay = roi.copy()
    overlay[:] = color
    cv2.addWeighted(overlay, alpha, roi, 1 - alpha, 0, dst=roi)


def draw_pill(frame, x0, y0, x1, y1, color):
    r = (y1 - y0) // 2
    if x1 - x0 > 2 * r:
        cv2.rectangle(frame, (x0 + r, y0), (x1 - r, y1), color, -1)
        cv2.circle(frame, (x0 + r, y0 + r), r, color, -1)
        cv2.circle(frame, (x1 - r, y0 + r), r, color, -1)
    else:
        cv2.rectangle(frame, (x0, y0), (x1, y1), color, -1)


def draw_landmark_point(frame, frac_x, frac_y, x0, y0, x1, y1):
    px, py = int(x0 + frac_x * (x1 - x0)), int(y0 + frac_y * (y1 - y0))
    cv2.circle(frame, (px, py), 8, cfg.COLOR_TEXT, -1)
    cv2.circle(frame, (px, py), 8, cfg.COLOR_PANEL, 2)


def draw_top_bar(frame, snap, w):
    draw_panel(frame, 0, 0, w, cfg.TOP_BAR_HEIGHT, cfg.COLOR_PANEL, cfg.PANEL_ALPHA)
    if snap["mode"] == "crawl":
        left_text = f"gear: {cfg.SPEED_LABELS[snap['base_index']]}"
        title = f"{cfg.PROJECT_NAME} - CRAWL MODE"
    else:
        left_text = f"grip: {snap['z_label']}"
        title = f"{cfg.PROJECT_NAME} - CLAW MODE"

    cv2.putText(frame, left_text, (16, 30), cv2.FONT_HERSHEY_SIMPLEX, cfg.LABEL_FONT_SCALE, cfg.COLOR_TEXT, 2)
    title_size = cv2.getTextSize(title, cv2.FONT_HERSHEY_SIMPLEX, cfg.TITLE_FONT_SCALE, 2)[0]
    cv2.putText(frame, title, (w // 2 - title_size[0] // 2, 32), cv2.FONT_HERSHEY_SIMPLEX,
                cfg.TITLE_FONT_SCALE, cfg.COLOR_TEXT, 2)

    conn_x = w - 150
    if snap["connected"]:
        conn_color, status = cfg.COLOR_CONNECTED, "connected"
    elif snap["connect_intent"]:
        conn_color, status = cfg.COLOR_CONNECTING, "connecting..."
    else:
        conn_color, status = cfg.COLOR_DISCONNECTED, "offline"
    cv2.circle(frame, (conn_x, 23), 7, conn_color, -1)
    cv2.putText(frame, status, (conn_x + 14, 29), cv2.FONT_HERSHEY_SIMPLEX,
                cfg.LABEL_FONT_SCALE, cfg.COLOR_TEXT, 1)

    voice_x = conn_x - 34
    voice_color = cfg.COLOR_VOICE_ACTIVE if snap["wake_active"] else cfg.COLOR_VOICE_IDLE
    cv2.circle(frame, (voice_x, 23), 6, voice_color, -1)


def draw_ui(frame, snap, x0, y0, x1, y1, w):
    draw_top_bar(frame, snap, w)
    cv2.rectangle(frame, (x0, y0), (x1, y1), cfg.COLOR_BOX, 2)

    if snap["mode"] == "crawl":
        _draw_crawl_ui(frame, snap, x0, y0, x1, y1)
    else:
        _draw_claw_ui(frame, snap, x0, y0, x1, y1)

    if not snap["hand_visible"]:
        cv2.putText(frame, "no hand in box - safe defaults active", (x0, y1 + 76),
                    cv2.FONT_HERSHEY_SIMPLEX, cfg.HINT_FONT_SCALE, cfg.COLOR_WARNING, 1)


def _draw_crawl_ui(frame, snap, x0, y0, x1, y1):
    mid_x = (x0 + x1) // 2
    cv2.line(frame, (mid_x, y0), (mid_x, y1), cfg.COLOR_BOX_CENTERLINE, 1)

    if snap["clutch_active"]:
        state_text = f"CLUTCH (fist held) - gear {cfg.SPEED_LABELS[snap['base_index']]} paused at 0"
    else:
        state_text = f"L:{snap['left_pwm']}  R:{snap['right_pwm']}  {'FWD' if snap['direction_forward'] else 'REV'}"
    cv2.putText(frame, state_text, (x0, y1 + 25), cv2.FONT_HERSHEY_SIMPLEX, cfg.HINT_FONT_SCALE, cfg.COLOR_TEXT_DIM, 1)

    sy0, sy1 = y1 + 40, y1 + 40 + cfg.SLIDER_THICKNESS
    draw_pill(frame, x0, sy0, x1, sy1, cfg.COLOR_SLIDER_TRACK)

    max_diff = cfg.TURN_LEVELS[-1]
    frac = snap["diff"] / max_diff if max_diff else 0
    cx = int(mid_x + frac * ((x1 - x0) / 2))
    fill_lo, fill_hi = (mid_x, cx) if cx >= mid_x else (cx, mid_x)
    draw_pill(frame, fill_lo, sy0, fill_hi, sy1, cfg.COLOR_SLIDER_FILL)
    cv2.circle(frame, (cx, (sy0 + sy1) // 2), cfg.SLIDER_THICKNESS // 2 - 2, cfg.COLOR_SLIDER_PUCK, -1)


def _draw_claw_ui(frame, snap, x0, y0, x1, y1):
    mid_x, mid_y = (x0 + x1) // 2, (y0 + y1) // 2
    cv2.line(frame, (mid_x, y0), (mid_x, y1), cfg.COLOR_BOX_CENTERLINE, 1)
    cv2.line(frame, (x0, mid_y), (x1, mid_y), cfg.COLOR_BOX_CENTERLINE, 1)

    hint = f"rotate:{snap['x_val']}  lift:{snap['y_val']}"
    cv2.putText(frame, hint, (x0, y0 - 10), cv2.FONT_HERSHEY_SIMPLEX, cfg.HINT_FONT_SCALE, cfg.COLOR_TEXT_DIM, 1)

    vx0, vx1 = x0 - cfg.SLIDER_MARGIN - cfg.SLIDER_THICKNESS, x0 - cfg.SLIDER_MARGIN
    vx0, vx1 = max(vx0, 2), max(vx1, 2 + cfg.SLIDER_THICKNESS)
    draw_pill(frame, vx0, y0, vx1, y1, cfg.COLOR_SLIDER_TRACK)
    frac_y = (cfg.LIFT_MAX_ANGLE - snap["y_val"]) / (cfg.LIFT_MAX_ANGLE - cfg.LIFT_MIN_ANGLE)
    py = int(y0 + frac_y * (y1 - y0))
    fill_lo, fill_hi = (mid_y, py) if py >= mid_y else (py, mid_y)
    draw_pill(frame, vx0, fill_lo, vx1, fill_hi, cfg.COLOR_SLIDER_FILL)
    cv2.circle(frame, ((vx0 + vx1) // 2, py), (vx1 - vx0) // 2 - 2, cfg.COLOR_SLIDER_PUCK, -1)

    sy0, sy1 = y1 + 40, y1 + 40 + cfg.SLIDER_THICKNESS
    draw_pill(frame, x0, sy0, x1, sy1, cfg.COLOR_SLIDER_TRACK)
    span = cfg.ROTATE_ANGLES["RIGHT"] - cfg.ROTATE_ANGLES["CENTER"]
    frac_x = (snap["x_val"] - cfg.ROTATE_ANGLES["CENTER"]) / span
    px = int(mid_x + frac_x * ((x1 - x0) / 2))
    fill_lo, fill_hi = (mid_x, px) if px >= mid_x else (px, mid_x)
    draw_pill(frame, fill_lo, sy0, fill_hi, sy1, cfg.COLOR_SLIDER_FILL)
    cv2.circle(frame, (px, (sy0 + sy1) // 2), cfg.SLIDER_THICKNESS // 2 - 2, cfg.COLOR_SLIDER_PUCK, -1)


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
        state.set_connect_intent(not state.get_connect_intent())
    elif k == cfg.KEY_TOGGLE_MODE:
        state.request_mode("claw" if state.get_mode() == "crawl" else "crawl")
    elif k == cfg.KEY_UPSHIFT_FALLBACK:
        state.shift_base(+1)
    elif k == cfg.KEY_DOWNSHIFT_FALLBACK:
        state.shift_base(-1)


def main():
    state = SharedState()

    udp_sender = UDPSender(state)
    udp_sender.start()

    voice = VoiceController(state)
    voice.start()

    mp_hands = mp.solutions.hands
    hands = mp_hands.Hands(
        max_num_hands=cfg.MAX_HANDS,
        model_complexity=cfg.TRACKING_QUALITY,
        min_detection_confidence=cfg.DETECTION_CONFIDENCE,
        min_tracking_confidence=cfg.TRACKING_CONFIDENCE,
    )

    cap = cv2.VideoCapture(cfg.CAMERA_ID)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.CAMERA_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.CAMERA_HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, cfg.CAMERA_FPS)
    try:
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    except Exception:
        pass

    if not cap.isOpened():
        print("[error] could not open camera - check CAMERA_ID in config.py")
        return

    window_title = f"{cfg.PROJECT_NAME} Control"
    smoothed_x = smoothed_y = None
    zone_cache = None
    tilt_zone = "NEUTRAL"
    last_mode = state.get_mode()

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("[error] camera read failed")
                break

            frame = cv2.flip(frame, 1)
            h, w = frame.shape[:2]
            if zone_cache is None or zone_cache[0] != w or zone_cache[1] != h:
                x0, y0, x1, y1 = zone_pixels(w, h)
                zone_cache = (w, h, x0, y0, x1, y1)
            else:
                _, _, x0, y0, x1, y1 = zone_cache

            cropped = frame[y0:y1, x0:x1]
            rgb = cv2.cvtColor(cropped, cv2.COLOR_BGR2RGB)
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
                    frac_x, frac_y = landmark_points[cfg.CRAWL_MODE_HAND_POINT]
                    smoothed_x = frac_x if smoothed_x is None else smoothed_x + (frac_x - smoothed_x) * cfg.SMOOTHING

                    clutch_active = cfg.CLUTCH_FIST_ENABLED and mapping.is_fist_closed(
                        landmark_points, cfg.FIST_FINGER_JOINTS, cfg.FIST_FINGER_COUNT)

                    speed_signed = cfg.SPEED_LEVELS[state.get_base_index()]
                    gear_magnitude = abs(speed_signed)
                    direction_forward = mapping.resolve_direction_forward(speed_signed)
                    effective_magnitude = 0 if clutch_active else gear_magnitude

                    diff = mapping.compute_diff(smoothed_x, cfg.TURN_LEVELS, cfg.TURN_DEADZONE) if effective_magnitude else 0
                    left, right = mapping.compute_left_right_absolute(effective_magnitude, diff, cfg.MAX_MOTOR_POWER)

                    state.set_crawl(diff, left, right, direction_forward, clutch_active)
                    draw_landmark_point(frame, frac_x, frac_y, x0, y0, x1, y1)

                    if cfg.ROTATION_SHIFT_ENABLED and cfg.WRIST_POINT in landmark_points \
                            and cfg.ROTATION_REFERENCE_POINT in landmark_points:
                        angle = mapping.compute_tilt_angle(
                            landmark_points[cfg.WRIST_POINT], landmark_points[cfg.ROTATION_REFERENCE_POINT])
                        new_zone = mapping.compute_tilt_zone(
                            angle, cfg.ROTATION_TRIGGER_DEGREES, cfg.ROTATION_RESET_DEGREES, tilt_zone)
                        if new_zone == "LEFT" and tilt_zone != "LEFT":
                            state.shift_base(-1)
                        elif new_zone == "RIGHT" and tilt_zone != "RIGHT":
                            state.shift_base(+1)
                        tilt_zone = new_zone
                else:
                    smoothed_x = None
                    tilt_zone = "NEUTRAL"
                    state.set_crawl(0, cfg.DRIVE_SAFE_DEFAULT["l"], cfg.DRIVE_SAFE_DEFAULT["r"], True, False)

            else:
                if hand_visible:
                    frac_x, frac_y = landmark_points[cfg.CLAW_MODE_HAND_POINT]
                    smoothed_x = frac_x if smoothed_x is None else smoothed_x + (frac_x - smoothed_x) * cfg.SMOOTHING
                    smoothed_y = frac_y if smoothed_y is None else smoothed_y + (frac_y - smoothed_y) * cfg.SMOOTHING

                    x_val = mapping.compute_x_discrete(smoothed_x, cfg.ROTATE_ANGLES, cfg.ROTATE_DEADZONE, cfg.ROTATE_TRIGGER)
                    y_val = mapping.compute_y_continuous(smoothed_y, cfg.LIFT_MIN_ANGLE, cfg.LIFT_MAX_ANGLE)
                    closed = mapping.is_fist_closed(landmark_points, cfg.FIST_FINGER_JOINTS, cfg.FIST_FINGER_COUNT)

                    state.set_claw(x_val, y_val, closed, "grab" if closed else "release")
                    draw_landmark_point(frame, frac_x, frac_y, x0, y0, x1, y1)
                else:
                    smoothed_x = smoothed_y = None
                    state.set_claw(cfg.ARM_SAFE_DEFAULT["x"], cfg.ARM_SAFE_DEFAULT["y"],
                                    cfg.ARM_SAFE_DEFAULT["grab"], "release")

            if mode != last_mode:
                voice.set_mode_context(mode)
                last_mode = mode

            draw_ui(frame, state.snapshot(), x0, y0, x1, y1, w)
            cv2.imshow(window_title, frame)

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
