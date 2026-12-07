#!/usr/bin/env python3
"""Offline command/physical-response comparison; never feeds truth to navigation.

Runs are independent sensor-driven replays, not a matched statistical benchmark.
Moving-command statistics use cmd_vx > 0.03 m/s, from goal send to arrival.
The reversal count uses +/-0.12 rad/s hysteresis to exclude near-zero noise.
"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from visualize_perception import style


def read_run(path):
    summary = json.loads((path / 'summary.json').read_text())
    start = summary['goal_sent']
    end = summary['estimated_arrival'] or float('inf')
    rows = [r for r in json.loads((path / 'observations.json').read_text())
            if start <= r['t'] <= end and 'cmd_wz' in r]
    if len(rows) < 2:
        raise ValueError(f'Insufficient command samples: {path}')
    t = np.array([r['t'] - start for r in rows])
    w = np.array([r['cmd_wz'] for r in rows])
    v = np.array([r.get('cmd_vx', 0.) for r in rows])
    moving = v > .03
    if not moving.any():
        raise ValueError(f'No moving command samples: {path}')
    signs = np.sign(w[moving][np.abs(w[moving]) > .12])
    truth = np.genfromtxt(path / 'simulation/truth.csv', delimiter=',', names=True)
    stats = {
        'run': str(path), 'arrived': summary['estimated_arrival'] is not None,
        'goal_to_arrival_s': end - start if np.isfinite(end) else None,
        'moving_cmd_w_rms_radps': float(np.sqrt(np.mean(w[moving] ** 2))),
        'moving_cmd_w_abs_p95_radps': float(np.percentile(abs(w[moving]), 95)),
        'moving_saturation_fraction_abs_w_above_058': float(np.mean(abs(w[moving]) > .58)),
        'moving_sign_reversals_threshold_012': int(np.count_nonzero(np.diff(signs))),
        'cmd_w_total_variation_per_second': float(np.abs(np.diff(w)).sum() / np.ptp(t)),
        'final_controller': summary['last'].get('control_state'),
        'final_planner': summary['last'].get('planner_state'),
    }
    diagnostics = path / 'tracking_diagnostics.json'
    if diagnostics.exists():
        tracked = json.loads(diagnostics.read_text())
        stats['stable_task_ids'] = sorted({r['task_id'] for r in tracked})
    return t, w, truth['t'] - (start - 1.), truth['wz'], stats


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('before', type=Path)
    ap.add_argument('after', type=Path)
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    style()
    fig, axes = plt.subplots(2, 1, figsize=(7.1, 4.6), sharex=True,
                             constrained_layout=True)
    results = []
    for ax, path, label, color in zip(axes, [args.before, args.after],
                                    ['修改前', '修改后'], ['#C84B31', '#0F4C81']):
        t, w, physical_t, physical_w, stats = read_run(path)
        results.append(stats)
        ax.plot(t, w, c=color, lw=1.5, label='转向指令')
        active = (physical_t >= 0) & (physical_t <= t[-1])
        ax.plot(physical_t[active], physical_w[active], c='#6B7280',
                ls='--', lw=.9, label='物理响应（离线评价）')
        ax.axhline(0, c='#D1D5DB', lw=.7)
        ax.set_ylabel('角速度 / (rad/s)')
        ax.set_title(label, loc='left', fontsize=10)
        ax.set_ylim(-.66, .66)
        ax.grid(c='#E5E7EB', ls='--', lw=.6)
        ax.legend(loc='upper right', ncol=2)
    axes[-1].set_xlabel('目标下发后的时间 / s')
    for extension in ['png', 'pdf']:
        fig.savefig(args.output / f'reference_yaw_comparison.{extension}',
                    dpi=300, bbox_inches='tight')
    plt.close(fig)
    result = {'runs': results,
              'scope': 'Independent runs, identical saved map and physical scene; '
                       'multiple changes applied together, not a statistical or isolated ablation claim.',
              'truth_usage': 'Offline evaluation/plotting only'}
    (args.output / 'reference_yaw_comparison.json').write_text(
        json.dumps(result, indent=2, ensure_ascii=False))
    print(json.dumps(result, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
