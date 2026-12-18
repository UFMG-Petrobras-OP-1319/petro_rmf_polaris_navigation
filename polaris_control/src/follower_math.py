"""Feedback-linearization command for the follower (pure, unit-tested)."""
import math


def unicycle_command(vx, vy, theta, d, kp_pos, v_max, w_max, preserve_curvature=True):
    """Turn the desired control-point velocity (vx, vy) into (v, omega).

    The control point sits d ahead of the body. With preserve_curvature both
    outputs shrink by the same factor when either limit is hit, so the robot
    keeps the path the vector field asks for (only slower). Clipping each one
    on its own instead turns the robot less than asked, which cuts corners
    around obstacles.
    """
    c, s = math.cos(theta), math.sin(theta)
    v = kp_pos * (vx * c + vy * s)
    w = (-vx * s + vy * c) / d
    if preserve_curvature:
        scale = 1.0
        if abs(v) > v_max:
            scale = min(scale, v_max / abs(v))
        if abs(w) > w_max:
            scale = min(scale, w_max / abs(w))
        return v * scale, w * scale
    return max(-v_max, min(v_max, v)), max(-w_max, min(w_max, w))
