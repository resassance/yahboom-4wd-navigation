import math


def valid(value, config):
    return not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value) and 0 < value <= config.max_distance_cm


def near(angle, distance, front):
    return distance * math.cos(math.radians(90 - angle)) <= front + 5


def refinement_candidates(scan, config):
    front = scan.get(90)
    if not valid(front, config):
        return []
    angles = sorted(scan)
    gaps = [(right - left, round((left + right) / 2)) for left, right in zip(angles, angles[1:]) if right - left > 3 and valid(scan[left], config) and valid(scan[right], config) and near(left, scan[left], front) != near(right, scan[right], front)]
    return [angle for _, angle in sorted(gaps, reverse=True) if angle not in scan][:8]


def estimate_occupied_area(scan, config):
    front = scan.get(90)
    if not valid(front, config):
        return None
    angles = sorted(scan)
    middle = angles.index(90)
    left = right = middle
    while left > 0 and valid(scan[angles[left - 1]], config) and near(angles[left - 1], scan[angles[left - 1]], front):
        left -= 1
    while right + 1 < len(angles) and valid(scan[angles[right + 1]], config) and near(angles[right + 1], scan[angles[right + 1]], front):
        right += 1
    points = [(config.sensor_forward_offset_cm + scan[a] * math.cos(math.radians(90-a)), scan[a] * math.sin(math.radians(90-a))) for a in angles[left:right+1]]
    ymin, ymax = min(y for _, y in points), max(y for _, y in points)
    bounded = left > 0 and right < len(angles) - 1 and valid(scan[angles[left-1]], config) and valid(scan[angles[right+1]], config)
    upper = None
    needed = None
    if bounded:
        outer = sorted((front + 5) * math.tan(math.radians(90-a)) for a in (angles[left-1], angles[right+1]))
        ymin_outer, ymax_outer = min(outer[0], ymin), max(outer[1], ymax)
        upper = ymax_outer - ymin_outer
        margin = config.robot_width_cm / 2 + config.clearance_margin_cm
        needed = {'left': max(0, -ymin_outer + margin), 'right': max(0, ymax_outer + margin)}
    return dict(bounded=bounded, width_lower_cm=ymax-ymin, width_upper_cm=upper, object_length_cm=None, points_cm=points, required_lateral_cm=needed, source='ultrasound_front_cluster')
