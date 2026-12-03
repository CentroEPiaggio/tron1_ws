"""Comparison report from the bags written by scenario_runner.

Usage: ros2 run tron1_eval report [output_dir]   (default eval_results/ in the workspace)
Writes <output_dir>/report/report.md (one table per scenario, plus the success rate per
controller), metrics.csv, and one plot per scenario (forward velocity and pitch).
"""
import csv
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import rosbag2_py  # noqa: E402
import yaml  # noqa: E402
from rclpy.serialization import deserialize_message  # noqa: E402
from rosidl_runtime_py.utilities import get_message  # noqa: E402

from tron1_eval import metrics as m  # noqa: E402

# One fixed color per controller (categorical slots in fixed order), so a controller keeps its
# color in every plot whatever subset of controllers is present.
COLORS = ['#2a78d6', '#eb6834', '#1baf7a', '#eda100', '#e87ba4', '#008300', '#6250d6', '#e34948']
KNOWN = ['rl_policy', 'lqr_wip', 'wbc_qp', 'pd_stand']
REFERENCE_INK = '#55554f'

COLUMNS = ['vel_rmse', 'yaw_rmse', 'pitch_std', 'pitch_max_dev', 'recovery_time', 'tau_peak', 'tau_rms',
           'energy', 'fell']


def read_bag(path):
    """Return {topic: [(t_ns, msg), ...]} with receive timestamps."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    data = {}
    while reader.has_next():
        topic, raw, t = reader.read_next()
        data.setdefault(topic, []).append((t, deserialize_message(raw, types[topic])))
    return data


def evaluate(run_dir):
    with open(os.path.join(run_dir, 'meta.yaml')) as f:
        meta = yaml.safe_load(f)
    data = read_bag(os.path.join(run_dir, 'bag'))
    t0, end = meta['t0_ns'], meta['scenario']['duration']

    def series(topic):
        rows = [((t - t0) * 1e-9, msg) for t, msg in data.get(topic, [])]
        return [r for r in rows if 0.0 <= r[0] <= end]

    gt, cmd, js = series('/tron1/sim/ground_truth'), series('/tron1/cmd_vel'), series('/tron1/joint_states')
    t = np.array([r[0] for r in gt])
    vx = np.array([r[1].twist.twist.linear.x for r in gt])
    wz = np.array([r[1].twist.twist.angular.z for r in gt])
    wy = np.array([r[1].twist.twist.angular.y for r in gt])
    quat = np.array([[o.w, o.x, o.y, o.z] for o in (r[1].pose.pose.orientation for r in gt)])
    pitch = m.pitch_from_quat(quat) if len(quat) else np.array([])
    tc = np.array([r[0] for r in cmd])
    vx_ref = m.hold(tc, [r[1].linear.x for r in cmd], t) if len(tc) else np.zeros_like(t)
    wz_ref = m.hold(tc, [r[1].angular.z for r in cmd], t) if len(tc) else np.zeros_like(t)

    res = {
        'vel_rmse': m.rmse(vx, vx_ref),
        'yaw_rmse': m.rmse(wz, wz_ref),
        'pitch_std': float(np.std(pitch)) if len(pitch) else float('nan'),
        'pitch_max_dev': float(np.max(np.abs(pitch - np.mean(pitch)))) if len(pitch) else float('nan'),
        'fell': bool(meta['fell']),
    }
    rec = [m.recovery_time(t, vx, vx_ref, wy, p['t'], p['duration']) for p in meta['pushes']]
    res['recovery_time'] = float(np.max(rec)) if rec else float('nan')
    res.update(m.joint_metrics(np.array([r[0] for r in js]),
                               [r[1].effort for r in js], [r[1].velocity for r in js]))
    curves = {'t': t, 'vx': vx, 'vx_ref': vx_ref, 'pitch': pitch}
    return res, curves


def main():
    root = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.environ.get('WORKSPACE', os.path.expanduser('~')), 'eval_results')
    out = os.path.join(root, 'report')
    os.makedirs(out, exist_ok=True)
    controllers = sorted(d for d in os.listdir(root) if d != 'report' and os.path.isdir(os.path.join(root, d)))
    results, curves = {}, {}
    for c in controllers:
        for s in sorted(os.listdir(os.path.join(root, c))):
            run = os.path.join(root, c, s)
            if os.path.exists(os.path.join(run, 'meta.yaml')):
                results[(c, s)], curves[(c, s)] = evaluate(run)
    scenarios = sorted({s for _, s in results})
    extra = [c for c in controllers if c not in KNOWN]
    color = {c: COLORS[i % len(COLORS)] for i, c in enumerate(KNOWN + extra)}

    with open(os.path.join(out, 'metrics.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['controller', 'scenario'] + COLUMNS)
        for (c, s), r in sorted(results.items()):
            w.writerow([c, s] + [r[k] for k in COLUMNS])

    lines = ['# TRON1 controller comparison', '', '## Success rate (no fall)', '',
             '| controller | success |', '|---|---|']
    for c in controllers:
        runs = [r for (cc, _), r in results.items() if cc == c]
        lines.append(f'| {c} | {sum(not r["fell"] for r in runs)}/{len(runs)} |')
    for s in scenarios:
        lines += ['', f'## {s}', '', f'![{s}]({s}.png)', '',
                  '| controller | ' + ' | '.join(COLUMNS) + ' |', '|---' * (len(COLUMNS) + 1) + '|']
        for c in controllers:
            if (c, s) in results:
                r = results[(c, s)]
                cells = [str(r[k]) if isinstance(r[k], bool) else f'{r[k]:.3f}' for k in COLUMNS]
                lines.append(f'| {c} | ' + ' | '.join(cells) + ' |')

        fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(8, 5))
        ref = next((curves[(c, s)] for c in controllers if (c, s) in curves), None)
        if ref is not None:
            ax1.plot(ref['t'], ref['vx_ref'], '--', color=REFERENCE_INK, lw=1.2, label='reference')
        for c in controllers:
            if (c, s) in curves:
                k = curves[(c, s)]
                ax1.plot(k['t'], k['vx'], color=color[c], lw=1.5, label=c)
                ax2.plot(k['t'], k['pitch'], color=color[c], lw=1.5, label=c)
        for ax in (ax1, ax2):
            ax.grid(color='#e4e3df', lw=0.8)
            ax.spines[['top', 'right']].set_visible(False)
        ax1.set_ylabel('forward velocity [m/s]')
        ax2.set_ylabel('pitch [rad]')
        ax2.set_xlabel('time [s]')
        ax1.legend(frameon=False)
        ax1.set_title(s)
        fig.tight_layout()
        fig.savefig(os.path.join(out, f'{s}.png'), dpi=120)
        plt.close(fig)

    with open(os.path.join(out, 'report.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print(f'report written to {out}')


if __name__ == '__main__':
    main()
