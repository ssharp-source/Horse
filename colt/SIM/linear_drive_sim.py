import math

def ik_2link(x, y, l1, l2, horse_knee=True):
    # returns (theta1, theta2) in radians
    D = (x*x + y*y - l1*l1 - l2*l2) / (2*l1*l2)
    D = max(-1.0, min(1.0, D))
    if horse_knee:
        theta2 = -math.acos(D)   # choose negative branch for backward knee
    else:
        theta2 = math.acos(D)
    k1 = l1 + l2*math.cos(theta2)
    k2 = l2*math.sin(theta2)
    theta1 = math.atan2(y, x) - math.atan2(k2, k1)
    return theta1, theta2

def actuator_length(theta1, theta2, l1, s, bx, by):
    # s = distance from knee along shank to attachment point
    # if attachment is on thigh above knee, set s = -d where d is distance from shoulder along thigh
    # P = shoulder + l1*unit_thigh + s*unit_shank
    px = l1*math.cos(theta1) + s*math.cos(theta1 + theta2)
    py = l1*math.sin(theta1) + s*math.sin(theta1 + theta2)
    L = math.hypot(px - bx, py - by)
    return L, (px, py)

# Example geometry
l1, l2 = 0.4, 0.5   # m
# Suppose actuator attaches to shank 0.05 m from knee toward foot:
s = 0.05
bx, by = 0.05, 0.15  # body anchor position
x, y = 0.7, 0.0      # desired foot position

theta1, theta2 = ik_2link(x, y, l1, l2, horse_knee=True)
L, P = actuator_length(theta1, theta2, l1, s, bx, by)
print("theta1, theta2 (deg):", math.degrees(theta1), math.degrees(theta2))
print("attachment point P:", P, "actuator length L:", L)
