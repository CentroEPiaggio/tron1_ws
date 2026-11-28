"""Metrics for one scenario run. Pure numpy; times in seconds from the scenario start."""
import numpy as np


def hold(t_ref, values, t):
    """Zero-order hold of a reference signal sampled at t_ref, evaluated at t."""
    idx = np.searchsorted(t_ref, t, side='right') - 1
    return np.asarray(values)[np.clip(idx, 0, len(values) - 1)]


def rmse(a, b):
    return float(np.sqrt(np.mean((np.asarray(a) - np.asarray(b)) ** 2))) if len(a) else float('nan')


def pitch_from_quat(q):
    """ZYX pitch from quaternions (N x 4, w x y z); positive = nose down."""
    w, x, y, z = np.asarray(q).T
    return np.arcsin(np.clip(2 * (w * y - x * z), -1, 1))


def recovery_time(t, vx, vx_ref, pitch_rate, push_t, push_dur, v_tol=0.1, rate_tol=0.2, hold_s=0.5):
    """Time from the push start until the robot stays recovered (velocity error and pitch rate
    within tolerance) for hold_s seconds. NaN if it never recovers."""
    ok = (np.abs(vx - vx_ref) < v_tol) & (np.abs(pitch_rate) < rate_tol) & (t >= push_t + push_dur)
    start = None
    for ti, good in zip(t, ok):
        if good:
            start = ti if start is None else start
            if ti - start >= hold_s:
                return float(start - push_t)
        else:
            start = None
    return float('nan')


def joint_metrics(t, tau, dq):
    """Peak and RMS joint torque [Nm] and an energy proxy: integral of sum |tau * dq| [J]."""
    tau, dq = np.asarray(tau), np.asarray(dq)
    if len(t) < 2:
        return {'tau_peak': float('nan'), 'tau_rms': float('nan'), 'energy': float('nan')}
    power = np.sum(np.abs(tau * dq), axis=1)
    return {
        'tau_peak': float(np.max(np.abs(tau))),
        'tau_rms': float(np.sqrt(np.mean(tau ** 2))),
        'energy': float(np.sum(0.5 * (power[1:] + power[:-1]) * np.diff(t))),
    }
