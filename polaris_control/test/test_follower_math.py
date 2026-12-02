import importlib.util
import math
from pathlib import Path

spec = importlib.util.spec_from_file_location(
    'follower_math', Path(__file__).parents[1] / 'src/follower_math.py')
fm = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fm)


def test_within_limits_is_plain_feedback_linearization():
    v, w = fm.unicycle_command(0.1, 0.0, 0.0, 0.15, 1.0, 0.2, 1.0)
    assert math.isclose(v, 0.1) and math.isclose(w, 0.0)
    v, w = fm.unicycle_command(0.0, 0.1, 0.0, 0.15, 1.0, 0.2, 1.0)
    assert math.isclose(v, 0.0) and math.isclose(w, 0.1 / 0.15)


def test_saturation_keeps_curvature():
    # 60 degrees off the heading: omega would be 1.15 rad/s > 1.0.
    vx, vy = 0.2 * math.cos(math.radians(60)), 0.2 * math.sin(math.radians(60))
    v0, w0 = fm.unicycle_command(vx, vy, 0.0, 0.15, 1.0, 10.0, 10.0)
    v, w = fm.unicycle_command(vx, vy, 0.0, 0.15, 1.0, 0.2, 1.0)
    assert math.isclose(w, 1.0)
    assert math.isclose(v / w, v0 / w0)          # same turning radius
    assert v < v0


def test_independent_clipping_remains_available():
    vx, vy = 0.2 * math.cos(math.radians(60)), 0.2 * math.sin(math.radians(60))
    v, w = fm.unicycle_command(vx, vy, 0.0, 0.15, 1.0, 0.2, 1.0, preserve_curvature=False)
    assert math.isclose(w, 1.0) and math.isclose(v, 0.1)


def test_reverse_is_limited_symmetrically():
    v, w = fm.unicycle_command(-1.0, 0.0, 0.0, 0.15, 1.0, 0.2, 1.0)
    assert math.isclose(v, -0.2) and math.isclose(w, 0.0)
