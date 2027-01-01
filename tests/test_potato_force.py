import numpy as np
import pytest

pytest.importorskip("scipy")
from tools.potato_force import PadForce
from tools.potato_cut import quick_strokes, STEP


def test_closed_loop_sign_and_saturation():
    control = PadForce()
    for _ in range(200):
        control.depths("hold", 1, [0, 1, 0], 1)
    np.testing.assert_allclose(control.offset, [2.8, -1.8, 2.8])
    assert control.depths("hold", 1, [1, 0, 1], 1)[0] < 2.8


def test_swing_unloads_without_winding_up():
    controller = PadForce()
    controller.offset[:] = 0.8
    travel = controller.depths("index", 45, [0, 0.2, 0.2], 1.0)
    assert travel[0] == 0 and controller.offset[0] == 0.8
    assert controller.depths("index", 100, [0, 0.2, 0.2], 1.0)[0] > 0.8
    previous = controller.offset.copy()
    travel = controller.depths("pair", 50, [0.2, 0, 0], 1.0)
    assert np.all(travel[1:] == 0) and travel[0] > previous[0]
    np.testing.assert_array_equal(controller.offset[1:], previous[1:])


def test_guide_offset_frozen_while_cutting():
    ctl = PadForce()
    for phase in ("align", "down", "up"):
        ctl.depths(phase, 0.5, [0, 0, 0], 1.0)
        assert ctl.offset[1] == 0 and ctl.offset[0] > 0


def test_timing_and_invalid_inputs():
    assert len(list(quick_strokes(True))) * STEP == pytest.approx(0.56)
    for value in ([0.1, np.nan, 0.2], [0, -1, 0.2]):
        with pytest.raises(ValueError, match="Invalid"):
            PadForce().depths("hold", 0, value, 1.0)
