"""Differential-drive kinematics, independent of ROS and hardware."""
import math


def wheels(v, w, radius, track, max_wheel):
    """Return wheel rad/s; scale together to preserve curvature."""
    if not all(math.isfinite(x) for x in (v, w, radius, track, max_wheel)):
        raise ValueError('Nonfinite kinematics input')
    if min(radius, track, max_wheel) <= 0:
        raise ValueError('Invalid geometry or wheel limit')
    left = (v - w * track / 2) / radius
    right = (v + w * track / 2) / radius
    peak = max(abs(left), abs(right))
    scale = min(1.0, max_wheel / peak) if peak else 1.0
    return left * scale, right * scale


def body(left, right, radius, track):
    """Convert wheel angular increments or rates to body distance/yaw."""
    return radius * (left + right) / 2, radius * (right - left) / track


def integrate(x, y, yaw, distance, delta_yaw):
    """Integrate a constant-curvature arc in the odom frame."""
    half = delta_yaw / 2
    sinc = math.sin(half) / half if abs(half) > 1e-8 else 1 - half**2 / 6
    chord = distance * sinc
    return (x + chord * math.cos(yaw + half),
            y + chord * math.sin(yaw + half),
            math.atan2(math.sin(yaw + delta_yaw), math.cos(yaw + delta_yaw)))
