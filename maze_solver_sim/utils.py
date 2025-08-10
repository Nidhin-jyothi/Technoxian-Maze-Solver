import math

def quaternion_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)

def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle

def get_avg_range(scan, angle_rad, width_deg: float = 0.8):
    if scan is None:
        return float('inf')
    import math
    half_span = math.radians(width_deg) / 2.0
    start_angle = angle_rad - half_span
    end_angle = angle_rad + half_span
    start_idx = int(round((start_angle - scan.angle_min) / scan.angle_increment))
    end_idx = int(round((end_angle - scan.angle_min) / scan.angle_increment))
    start_idx = max(0, start_idx)
    end_idx = min(len(scan.ranges) - 1, end_idx)
    vals = [r for i, r in enumerate(scan.ranges[start_idx:end_idx+1]) if math.isfinite(r)]
    return sum(vals) / len(vals) if vals else (scan.range_max if hasattr(scan, 'range_max') else 10.0)
