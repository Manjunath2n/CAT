"""
mapping.py
==========
All the pure math that turns a raw hand coordinate into a robot command.
Deliberately has ZERO dependency on cv2/mediapipe so it can be unit tested
in isolation and reasoned about independently of the video pipeline.
"""

from typing import Dict, Tuple, List, Sequence


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def compute_diff(x_norm: float, zone_x_min: float, zone_x_max: float,
                  diff_levels: Sequence[int], deadzone_fraction: float) -> int:
    """
    Crawl-mode steering differential.

    x_norm: raw x of the tracked point, normalized 0..1 in the full frame.
    Returns a signed value picked from diff_levels (0 if inside the dead
    zone), negative = left, positive = right.
    """
    x = clamp(x_norm, zone_x_min, zone_x_max)
    center = (zone_x_min + zone_x_max) / 2.0
    half_width = (zone_x_max - zone_x_min) / 2.0
    offset = x - center

    sign = 1 if offset > 0 else (-1 if offset < 0 else 0)
    abs_offset = abs(offset)

    deadzone = half_width * deadzone_fraction
    if abs_offset <= deadzone or sign == 0:
        return 0

    remaining = half_width - deadzone
    n = len(diff_levels)
    bin_width = remaining / n
    idx = int((abs_offset - deadzone) / bin_width)
    idx = min(idx, n - 1)

    return sign * diff_levels[idx]


def compute_left_right(base: int, diff: int, pwm_limit: int) -> Tuple[int, int]:
    """
    left = base + diff, right = base - diff, both clamped to +/- pwm_limit.
    Sign of the result encodes direction (fwd/rev); magnitude is the PWM.
    """
    left = clamp(base + diff, -pwm_limit, pwm_limit)
    right = clamp(base - diff, -pwm_limit, pwm_limit)
    return int(round(left)), int(round(right))


def shift_index(current_index: int, direction: int, length: int) -> int:
    """Move an index up/down by 1 step, clamped to [0, length - 1]."""
    return int(clamp(current_index + direction, 0, length - 1))


def compute_x_discrete(x_norm: float, zone_x_min: float, zone_x_max: float,
                        values: Dict[str, int], deadzone_fraction: float,
                        side_trigger_fraction: float) -> int:
    """
    Claw-mode continuous-rotation servo (X). Discrete three-state output:
    CENTER near the middle, LEFT/RIGHT once the hand crosses the trigger
    threshold. The zone between the dead-zone and the trigger threshold is
    a neutral gap (still CENTER) so the three states are unambiguous.
    """
    x = clamp(x_norm, zone_x_min, zone_x_max)
    center = (zone_x_min + zone_x_max) / 2.0
    half_width = (zone_x_max - zone_x_min) / 2.0
    offset = x - center
    abs_offset = abs(offset)

    deadzone = half_width * deadzone_fraction
    if abs_offset <= deadzone:
        return values["CENTER"]

    side_threshold = half_width * side_trigger_fraction
    if abs_offset >= side_threshold:
        return values["RIGHT"] if offset > 0 else values["LEFT"]

    return values["CENTER"]


def compute_y_continuous(y_norm: float, zone_y_min: float, zone_y_max: float,
                          angle_min: int, angle_max: int) -> int:
    """
    Claw-mode positional servo (Y). Continuous mapping, top of the zone =
    angle_max, bottom = angle_min, so the physical vertical center of the
    box lands exactly on the midpoint angle (90 with default config).
    """
    y = clamp(y_norm, zone_y_min, zone_y_max)
    frac = (y - zone_y_min) / (zone_y_max - zone_y_min)   # 0 at top, 1 at bottom
    angle = angle_max - frac * (angle_max - angle_min)
    return int(round(clamp(angle, angle_min, angle_max)))


def is_fist_closed(landmark_points: Dict[int, Tuple[float, float]],
                    finger_pairs: List[Tuple[int, int]],
                    threshold_count: int) -> bool:
    """
    landmark_points: {landmark_index: (x, y)} - works with normalized OR
    pixel coordinates, since only the relative y of tip vs. pip matters.
    A finger is "curled" when its tip sits below (greater y than) its PIP
    joint. threshold_count curled fingers or more => fist is closed.
    """
    curled = 0
    for tip_idx, pip_idx in finger_pairs:
        tip_y = landmark_points[tip_idx][1]
        pip_y = landmark_points[pip_idx][1]
        if tip_y > pip_y:
            curled += 1
    return curled >= threshold_count
