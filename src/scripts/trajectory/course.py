"""Settings for the full Lecture 10 course used by floor-route-v11."""
from .route import Limits, circle_profile, exit_bearing, make_path, verify_profile

# The blends approach the circle at the lower speed. Once curvature is constant
# the robot can accelerate to cruise and brake to the exit junction speed.
BLEND_LIMITS = Limits(speed=1.00, arc=0.45, accel=1.50, brake=1.25, lateral=1.00)
CIRCLE_SPEED_MPS = 0.80
CIRCLE_ACCEL_MPS2 = 0.50
CIRCLE_BRAKE_MPS2 = 0.80
YAW_RATE_RAD_S = 2.0
YAW_ACCEL_RAD_S2 = 8.0
ENTRY_BLEND_M = 0.12
EXIT_BLEND_M = 0.10
BRAKE_ANTICIPATION_MS = 60
EXIT_PREVIEW_MS = 120


def course_path(exit_blend_m=EXIT_BLEND_M):
    """Round the two corners, solve for feasible speeds, then set the circle ramp."""
    base = make_path((ENTRY_BLEND_M, exit_blend_m), exit_bearing("parallel"),
                     YAW_RATE_RAD_S, YAW_ACCEL_RAD_S2, BLEND_LIMITS)
    path = circle_profile(base, CIRCLE_SPEED_MPS, CIRCLE_ACCEL_MPS2, CIRCLE_BRAKE_MPS2)
    if path is None:
        raise ValueError("Circle is too short to reach cruise and brake before the exit blend")
    verify_profile(path, YAW_RATE_RAD_S, YAW_ACCEL_RAD_S2)
    return path
