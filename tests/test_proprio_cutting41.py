"""Contact decisions must tolerate chatter and remain independent of audit truth."""

from types import SimpleNamespace as NS

import numpy as np

from cooking.proprio_cutting41 import GeometricContact, PhaseLoadProxy, contact_geometry


def test_contact_hysteresis_rejects_single_sample_and_requires_overlap():
    detector = GeometricContact()
    touching = [-.02, .2, .2]
    separated = [.04, .2, .2]
    assert not detector.observe(touching)
    assert not detector.observe(separated)
    assert not detector.observe(touching)
    assert detector.observe(touching)
    assert detector.observe(separated)
    assert detector.observe(separated)
    assert not detector.observe(separated)
    for _ in range(5):
        assert not detector.observe([-.1, 0., .2])
        assert not detector.observe([-.1, .2, 0.])


def test_contact_geometry_needs_only_robot_transforms_and_cad():
    data = NS(geom_xmat=np.tile(np.eye(3).ravel(), (2, 1)),
              geom_xpos=np.zeros((2, 3)))
    shield = np.array([[0., 0., 0.], [.02, .01, .04]])
    blade = np.array([[0., -.01, 0.], [.02, .00002, .04]])
    first = contact_geometry(data, 0, 1, shield, blade)
    np.testing.assert_allclose(first, [-.02, 1., 1.])
    data.geom_xpos += [.5, .1, .2]
    data.contact = ["forbidden contact truth"]
    np.testing.assert_allclose(contact_geometry(data, 0, 1, shield, blade), first)


def constant_model(value):
    return {"mean": [0.] * 51, "scale": [1.] * 51,
            "weights": [(np.zeros((1, 51)).tolist(), [value])]}


def test_phase_handover_is_bounded_and_both_histories_remain_current():
    task = NS(phase="SUPPORT_RETREAT")
    proxy = PhaseLoadProxy(constant_model(.5), constant_model(.1), lambda: task.phase)
    np.testing.assert_allclose(proxy.observe(np.zeros((3, 16))), .5)
    task.phase = "RELEASE_MOVE"
    for i in range(5):
        raw = np.full((3, 16), i + 1.)
        np.testing.assert_allclose(proxy.observe(raw), .5 - .08 * (i + 1))
        np.testing.assert_array_equal(proxy.loaded.history[-1], raw)
        np.testing.assert_array_equal(proxy.transfer.history[-1], raw)
    task.phase = "SUPPORT_RETREAT"
    for i in range(5):
        np.testing.assert_allclose(proxy.observe(raw), .1 + .08 * (i + 1))
