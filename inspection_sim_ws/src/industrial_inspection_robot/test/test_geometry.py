import math
import pytest

from industrial_inspection_robot.geometry import deproject_pixel, sector_minimum


def test_sector_minimum_uses_scan_angles_not_midpoint_assumption():
    ranges = [5.0] * 181
    ranges[90] = 0.7
    ranges[20] = 0.2
    result = sector_minimum(ranges, -math.pi / 2, math.pi / 180, 0.0,
                            math.radians(10), 0.05, 10.0)
    assert result == pytest.approx(0.7)


def test_sector_minimum_discards_invalid_measurements():
    assert sector_minimum([float('nan'), float('inf'), 0.1], -0.1, 0.1,
                          0.0, 0.2, 0.2, 5.0) is None


def test_deproject_pixel_center():
    assert deproject_pixel(320, 240, 2.0, 500, 500, 320, 240) == (0.0, 0.0, 2.0)


def test_deproject_pixel_right_and_down():
    x, y, z = deproject_pixel(370, 290, 2.0, 500, 500, 320, 240)
    assert x == pytest.approx(0.2)
    assert y == pytest.approx(0.2)
    assert z == pytest.approx(2.0)


@pytest.mark.parametrize('args', [
    (10, 10, 0, 500, 500, 320, 240),
    (10, 10, 1, 0, 500, 320, 240),
    (10, 10, float('nan'), 500, 500, 320, 240),
])
def test_deproject_rejects_invalid_inputs(args):
    with pytest.raises(ValueError):
        deproject_pixel(*args)
