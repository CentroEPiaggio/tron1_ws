import numpy as np

from tron1_eval import metrics as m


def test_hold_and_rmse():
    t_ref = np.array([0.0, 1.0])
    ref = m.hold(t_ref, [0.0, 1.0], np.array([0.0, 0.5, 1.0, 2.0]))
    assert list(ref) == [0.0, 0.0, 1.0, 1.0]
    assert m.rmse([1.0, 1.0], [0.0, 0.0]) == 1.0


def test_pitch_sign():
    # rotation of +0.1 rad about y (nose down) -> pitch +0.1
    q = [[np.cos(0.05), 0.0, np.sin(0.05), 0.0]]
    assert abs(m.pitch_from_quat(q)[0] - 0.1) < 1e-9


def test_recovery_time():
    t = np.arange(0, 5, 0.01)
    vx = np.where((t > 1.0) & (t < 2.0), 0.5, 0.0)  # disturbed between 1 and 2 s
    rec = m.recovery_time(t, vx, np.zeros_like(t), np.zeros_like(t), push_t=1.0, push_dur=0.2)
    assert abs(rec - 1.0) < 0.02
    assert np.isnan(m.recovery_time(t, np.ones_like(t), np.zeros_like(t), np.zeros_like(t), 1.0, 0.2))


def test_joint_metrics():
    t = np.array([0.0, 1.0])
    r = m.joint_metrics(t, [[2.0, -1.0], [2.0, -1.0]], [[1.0, 1.0], [1.0, 1.0]])
    assert r['tau_peak'] == 2.0
    assert abs(r['energy'] - 3.0) < 1e-12
