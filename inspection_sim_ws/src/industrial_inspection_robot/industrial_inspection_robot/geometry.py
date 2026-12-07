"""Pure geometry helpers shared by perception and unit tests."""
import math


def finite_range(value, range_min, range_max):
    return math.isfinite(value) and range_min <= value <= range_max


def sector_minimum(ranges, angle_min, angle_increment, center_angle, half_width, range_min, range_max):
    """Minimum valid LaserScan range in an angular sector; no midpoint assumption."""
    valid = []
    for index, distance in enumerate(ranges):
        angle = angle_min + index * angle_increment
        delta = math.atan2(math.sin(angle - center_angle), math.cos(angle - center_angle))
        if abs(delta) <= half_width and finite_range(distance, range_min, range_max):
            valid.append(float(distance))
    return min(valid) if valid else None


def deproject_pixel(u, v, depth_m, fx, fy, cx, cy):
    """Deproject into camera optical coordinates: X right, Y down, Z forward."""
    if not all(math.isfinite(x) for x in (u, v, depth_m, fx, fy, cx, cy)):
        raise ValueError('Projection inputs must be finite')
    if depth_m <= 0.0 or fx <= 0.0 or fy <= 0.0:
        raise ValueError('Depth and focal lengths must be positive')
    return ((u - cx) * depth_m / fx, (v - cy) * depth_m / fy, depth_m)
