"""Device-free checks for the V5-B differential experiment."""
import numpy as np
import pytest

from tools.real import cplus_orange_b as b


@pytest.fixture(scope='module')
def plan():
    return b.trajectory()


def test_commands_are_open_loop(plan):
    delta = b.preset_delta()
    assert np.array_equal(delta.reshape(5, 4)[[0, 4]], np.zeros((2, 4)))
    kin = b.Model()
    for j, mm in enumerate((-2., 6., -1.5), 1):
        sl = slice(4*j, 4*j+4)
        shift = kin.fk(j, (b.Q+delta)[sl])-kin.fk(j, b.Q[sl])
        assert np.linalg.norm(shift-b.UP*mm)<.02
    assert np.allclose(plan[-1][-1], b.Q)
    x = np.array([row[2] for row in plan])
    assert x[0]==0 and x[-1]==5 and np.min(np.diff(x))>=0
    assert np.max(np.diff(x))/b.DT < 7.15


def test_no_contact_when_separated(plan):
    row, data = b.run(b.model(80), plan, 'half', -1.)
    assert row['peak_any_n']==0 and np.all(data[:, 5:]==0)


def test_softening_and_fixed_preshape_are_separate_effects(plan):
    bench = b.model(80)
    baseline, _ = b.run(bench, plan, 'reference', 9.)
    soft, flat_data = b.run(bench, plan, 'soft_middle', 9.)
    curve, curve_data = b.run(bench, plan, 'soft_middle', 9., curved=True)
    assert np.array_equal(flat_data[:, :5], curve_data[:, :5])
    assert soft['middle_hold_n'] < baseline['middle_hold_n']
    assert soft['half2_moving_max_n']>0 and soft['half2_support_min_n']==0
    for half in (1, 2):
        assert curve[f'half{half}_support_min_n']>0
        assert curve[f'half{half}_moving_max_n']==0
