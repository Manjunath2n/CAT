import math
from typing import Dict, Tuple, List, Sequence, Optional


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def compute_diff(frac_x: float, diff_levels: Sequence[int], deadzone_fraction: float) -> int:
    """0..1 position across the box -> signed turn value (negative=left)."""
    x = clamp(frac_x, 0.0, 1.0)
    offset = x - 0.5
    half_width = 0.5

    sign = 1 if offset > 0 else (-1 if offset < 0 else 0)
    abs_offset = abs(offset)

    deadzone = half_width * deadzone_fraction
    if abs_offset <= deadzone or sign == 0:
        return 0

    remaining = half_width - deadzone
    n = len(diff_levels)
    bin_width = remaining / n
    idx = min(int((abs_offset - deadzone) / bin_width), n - 1)
    return sign * diff_levels[idx]


def resolve_direction_forward(speed_signed: int) -> bool:
    return speed_signed >= 0


def compute_left_right_absolute(speed_magnitude: int, diff: int, power_max: int = 255) -> Tuple[int, int]:
    """Strictly non-negative wheel outputs; direction travels separately."""
    if speed_magnitude == 0:
        return 0, 0
    left = clamp(speed_magnitude + diff, 0, power_max)
    right = clamp(speed_magnitude - diff, 0, power_max)
    return int(round(left)), int(round(right))


def shift_index(current_index: int, direction: int, length: int) -> int:
    return int(clamp(current_index + direction, 0, length - 1))


def compute_x_discrete(frac_x: float, values: Dict[str, int],
                        deadzone_fraction: float, side_trigger_fraction: float) -> int:
    x = clamp(frac_x, 0.0, 1.0)
    offset = x - 0.5
    half_width = 0.5
    abs_offset = abs(offset)

    deadzone = half_width * deadzone_fraction
    if abs_offset <= deadzone:
        return values["CENTER"]

    side_threshold = half_width * side_trigger_fraction
    if abs_offset >= side_threshold:
        return values["RIGHT"] if offset > 0 else values["LEFT"]
    return values["CENTER"]


def compute_y_continuous(frac_y: float, angle_min: int, angle_max: int) -> int:
    y = clamp(frac_y, 0.0, 1.0)
    angle = angle_max - y * (angle_max - angle_min)
    return int(round(clamp(angle, angle_min, angle_max)))


def is_fist_closed(landmark_points: Dict[int, Tuple[float, float]],
                    finger_pairs: List[Tuple[int, int]],
                    threshold_count: int) -> bool:
    curled = 0
    for tip_idx, pip_idx in finger_pairs:
        if landmark_points[tip_idx][1] > landmark_points[pip_idx][1]:
            curled += 1
    return curled >= threshold_count



def to_three_digit(value: int) -> str:
    return f"{int(clamp(round(value), 0, 255)):03d}"


def build_packet(m: int, d: int, xxx_value: int, yyy_value: int) -> str:
    assert m in (0, 1) and d in (0, 1)
    return f"{m}{d}{to_three_digit(xxx_value)}{to_three_digit(yyy_value)}"


def parse_packet(packet: str) -> Optional[dict]:
    """Reference parser mirroring the ESP32's own char-by-char logic."""
    if len(packet) != 8 or not packet.isdigit():
        return None
    return {"m": int(packet[0]), "d": int(packet[1]),
            "xxx": int(packet[2:5]), "yyy": int(packet[5:8])}



def build_voice_grammar(wake_word: str, commands: Dict[str, List[str]],
                         allowed_actions: Optional[List[str]] = None) -> List[str]:
    """Every allowed full utterance, e.g. 'cat connect', 'cat open claw'.
    If allowed_actions is given, only those action keys are included -
    this is how the grammar gets narrowed per mode (smaller = faster and
    can't accidentally recognize an irrelevant/unsafe command)."""
    if allowed_actions is not None:
        commands = {k: v for k, v in commands.items() if k in allowed_actions}
    phrases = [f"{wake_word} {p}" for phrases in commands.values() for p in phrases]
    return phrases + ["[unk]"]


def match_voice_command(text: str, wake_word: str, commands: Dict[str, List[str]]) -> Optional[str]:
    """Returns the action key (e.g. 'UPSHIFT') or None."""
    tokens = text.strip().split()
    if not tokens or tokens[0] != wake_word:
        return None
    remainder = " ".join(tokens[1:])
    for action, phrases in commands.items():
        if remainder in phrases:
            return action
    return None


def wake_word_confidence_ok(words_info: List[dict], wake_word: str, threshold: float) -> bool:
    """words_info: vosk's per-word result list [{'word':.., 'conf':..}, ...]."""
    for w in words_info:
        if w.get("word") == wake_word:
            return w.get("conf", 0.0) >= threshold
    return True  



def compute_tilt_angle(wrist_point: Tuple[float, float], reference_point: Tuple[float, float]) -> float:
    """Degrees off vertical for the wrist->reference vector. 0 = straight
    up, positive = tilted right, negative = tilted left."""
    dx = reference_point[0] - wrist_point[0]
    dy = reference_point[1] - wrist_point[1]
    return math.degrees(math.atan2(dx, -dy))


def compute_tilt_zone(angle_deg: float, trigger_deg: float, reset_deg: float, previous_zone: str) -> str:
    """Edge-triggered zone with hysteresis: once tilted past trigger_deg it
    reports LEFT/RIGHT; it won't report that zone again until the hand
    passes back through the reset_deg neutral band first."""
    if angle_deg >= trigger_deg:
        return "RIGHT"
    if angle_deg <= -trigger_deg:
        return "LEFT"
    if abs(angle_deg) <= reset_deg:
        return "NEUTRAL"
    return previous_zone
