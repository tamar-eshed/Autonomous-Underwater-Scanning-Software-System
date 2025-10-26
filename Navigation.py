import math, random
from point import Point

identify_object = lambda a: " פצצה" if a > -18 else " גוף אחר" if a > -40 else " אין עצם"
sonar_directions = [
    {"name": "קדימה", "vector": (1, 0, 0), "horizontal_angle_offset_deg": 0, "vertical_angle_offset_deg": 0},
    {"name": "ימין", "vector": (0, 1, 0), "horizontal_angle_offset_deg": -90, "vertical_angle_offset_deg": 0},
    {"name": "שמאל", "vector": (0, -1, 0), "horizontal_angle_offset_deg": 90, "vertical_angle_offset_deg": 0},
    {"name": "למעלה", "vector": (0, 0, 1), "horizontal_angle_offset_deg": 0, "vertical_angle_offset_deg": 90},
    {"name": "למטה", "vector": (0, 0, -1), "horizontal_angle_offset_deg": 0, "vertical_angle_offset_deg": -90}
]
#זווית היגוי
def calculate_steering_correction(A: Point, B: Point, heading: float) -> float:
    if abs(A.x - B.x) < 0.1 and abs(A.y - B.y) < 0.1: return 0.0
    dx, dy = B.x - A.x, B.y - A.y
    if dx == 0 and dy == 0: return 0.0
    target_angle_deg = (math.degrees(math.atan2(dy, dx)) + 360) % 360
    correction = target_angle_deg - heading
    return (correction + 180) % 360 - 180

def calculate_next_position(current_p: Point, target_p: Point, heading_deg: float, step_d: float = 1.0) -> Point:
    dist = math.sqrt((current_p.x - target_p.x)**2 + (current_p.y - target_p.y)**2 + (current_p.z - target_p.z)**2)
    if dist < 0.01: return target_p
    dx, dy, dz = (target_p.x - current_p.x) / dist, (target_p.y - current_p.y) / dist, (target_p.z - current_p.z) / dist
    return Point(current_p.x + dx * step_d, current_p.y + dy * step_d, current_p.z + dz * step_d)

def main_sonar() -> list[dict]:
    def simulate(d_info: dict) -> dict:
        t, a = random.uniform(0.01, 0.1), random.uniform(-100, -18)
        return {
            "direction": d_info["name"],
            "distance_m": round(1500 * t / 2, 2),
            "amplitude_db": round(a, 2),
            "identity": identify_object(a),
            "horizontal_angle_offset_deg": d_info["horizontal_angle_offset_deg"],
            "vertical_angle_offset_deg": d_info["vertical_angle_offset_deg"]
        }
    return [simulate(s) for s in sonar_directions]

def calculate_mine_position(robot_point: Point, distance: float, robot_heading_deg: float,
                            horizontal_angle_offset_deg: float, vertical_angle_offset_deg: float) -> Point:
    abs_h_angle_rad = math.radians(robot_heading_deg + horizontal_angle_offset_deg)
    v_angle_rad = math.radians(vertical_angle_offset_deg)
    r = distance * math.cos(v_angle_rad)
    delta_z = distance * math.sin(v_angle_rad)
    delta_x, delta_y = r * math.cos(abs_h_angle_rad), r * math.sin(abs_h_angle_rad)
    return Point(robot_point.x + delta_x, robot_point.y + delta_y, min(robot_point.z + delta_z, 0))