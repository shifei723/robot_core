#!/usr/bin/env python3
"""Offline audit of position-only stopping and angular feedback.

Truth is used only here for evaluation, never published back to navigation.
The 0.18 m neighbourhood is the controller's existing acceptance radius;
0.25 m is the pre-existing independent physical evaluation tolerance.
Before/after runs are independent, not paired deterministic replays.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def read_json(path):
    return json.loads(path.read_text())


def evaluate(folder, mapping, goal_file):
    summary = read_json(folder / 'summary.json')
    goal = read_json(goal_file)
    truth = np.genfromtxt(folder / 'simulation/truth.csv', delimiter=',', names=True)
    survey = np.genfromtxt(mapping / 'simulation/truth.csv', delimiter=',', names=True)
    target = np.array([np.interp(goal['source_stamp']-1., survey['t'], survey[k])
                       for k in ['x', 'y']])
    observations = read_json(folder / 'observations.json')
    times = np.array([r['t']-1. for r in observations])
    feedback = np.array([r['measured_yaw_rate'] for r in observations])
    physical_w = np.interp(times, truth['t'], truth['wz'])
    start = summary['goal_sent'] - 1.
    end = summary['estimated_arrival']-1. if summary['estimated_arrival'] else truth['t'][-1]
    active = (times >= start) & (times <= end)
    diag = read_json(folder / 'tracking_diagnostics.json')
    stamps = np.array([r['stamp']-1. for r in diag])
    distances = np.array([r['goal_distance'] for r in diag])
    # Midpoint integration keeps disjoint neighbourhood visits separate.
    mid = .5*(truth['t'][1:]+truth['t'][:-1])
    near = ((mid >= max(start, stamps[0])) & (mid <= min(end, stamps[-1])) &
            (np.interp(mid, stamps, distances) <= .18))
    rotation = .5*(np.abs(truth['wz'][1:])+np.abs(truth['wz'][:-1]))*np.diff(truth['t'])
    error = float(np.linalg.norm(np.array([truth['x'][-1], truth['y'][-1]])-target))
    map_hash = hashlib.sha256((mapping / 'map.db').read_bytes()).hexdigest()
    database_unchanged = map_hash == hashlib.sha256((folder / 'map.db').read_bytes()).hexdigest()
    physical_stop = abs(truth['vx'][-1]) < .03 and abs(truth['wz'][-1]) < .05
    contact_samples = int(np.count_nonzero(truth['collision']))
    clearance_contacts = int(np.count_nonzero(truth['height_contact']))
    result = dict(run=str(folder), completed=summary['completed'],
                  goal_to_arrival_s=end-start if summary['estimated_arrival'] else None,
                  final_physical_goal_error_m=error,
                  final_physical_speed_mps=float(truth['vx'][-1]),
                  final_physical_yaw_rate_radps=float(truth['wz'][-1]),
                  angular_feedback_rmse_radps=float(np.sqrt(np.mean((feedback[active]-physical_w[active])**2))),
                  angular_feedback_peak_radps=float(np.max(np.abs(feedback[active]))),
                  goal_neighbourhood_yaw_travel_deg=float(np.rad2deg(rotation[near].sum())),
                  final_heading_deg=float(np.rad2deg(truth['yaw'][-1])),
                  contact_samples=contact_samples, height_contact_samples=clearance_contacts,
                  minimum_leg_height_m=float(truth['leg_height'].min()),
                  final_leg_height_m=float(truth['leg_height'][-1]),
                  final_controller_state=summary['last'].get('control_state'),
                  database_unchanged=database_unchanged,
                  truth_subscribers=summary.get('truth_subscribers'))
    result['physical_stop_passed'] = bool(summary['completed'] and physical_stop and error <= .25 and
        not contact_samples and not clearance_contacts and truth['leg_height'].min() >= .14 and
        database_unchanged and not summary.get('truth_subscribers') and
        summary['last'].get('control_state') == 'GOAL_REACHED')
    return result


def plot(before, after, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from visualize_perception import style
    style()
    fig, axes = plt.subplots(2, 2, figsize=(8., 4.8), constrained_layout=True)
    for col, (folder, name, color) in enumerate([(before, '修复前', '#C84B31'),
                                                (after, '修复后', '#0F4C81')]):
        s = read_json(folder/'summary.json')
        d = np.genfromtxt(folder/'simulation/truth.csv', delimiter=',', names=True)
        r = read_json(folder/'observations.json')
        start = s['goal_sent']-1.
        t = np.array([a['t']-1. for a in r])
        active = (d['t'] >= start)
        axes[0,col].plot(d['t'][active]-start, np.rad2deg(np.unwrap(d['yaw'][active])), c=color, lw=1.8)
        axes[0,col].set_title(name, fontsize=10)
        axes[0,col].set_ylabel('实际航向角 / °')
        axes[1,col].plot(d['t'][active]-start, d['wz'][active], c='#6B7280', lw=1.2, label='物理响应（离线）')
        valid = t >= start
        axes[1,col].plot(t[valid]-start, np.array([a['measured_yaw_rate'] for a in r])[valid],
                         c=color, ls='--', lw=1.4, label='里程计角速度')
        axes[1,col].set_ylabel('角速度 / (rad/s)')
        axes[1,col].set_xlabel('目标下发后时间 / s')
        axes[1,col].legend(fontsize=8)
        for ax in axes[:,col]:
            ax.axvline(s['estimated_arrival']-s['goal_sent'], c='#9CA3AF', ls=':', lw=.8)
            ax.grid(c='#E5E7EB', ls='--', lw=.6)
    # Identical scales prevent an autoscaled panel from overstating improvement.
    end = max(read_json(p/'summary.json')['estimated_arrival'] -
              read_json(p/'summary.json')['goal_sent'] + 4. for p in [before, after])
    for ax in axes[0]:
        ax.set_ylim(-35., 65.)
    for ax in axes[1]:
        ax.set_ylim(-.65, .65)
    for ax in axes.flat:
        ax.set_xlim(0., end)
    for ext in ['png', 'pdf']:
        fig.savefig(output/f'heading_feedback_comparison.{ext}', dpi=300, bbox_inches='tight')
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mapping', type=Path, required=True)
    parser.add_argument('--before', type=Path, nargs='+', required=True)
    parser.add_argument('--after', type=Path, nargs='+', required=True)
    parser.add_argument('--flat', type=Path)
    parser.add_argument('--flat-goal', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if bool(args.flat) != bool(args.flat_goal):
        parser.error('--flat and --flat-goal must be supplied together')
    args.output.mkdir(parents=True, exist_ok=True)
    goal = args.mapping/'recorded_goal.json'
    result = dict(before=[evaluate(p, args.mapping, goal) for p in args.before],
                  after=[evaluate(p, args.mapping, goal) for p in args.after],
                  scope='Independent sensor-driven physical simulations; not a statistical benchmark. '
                        'No retuning of geometry, camera, speed, clearance, or goal acceptance radii.',
                  angular_feedback='Bias-corrected IMU rate in VINS body, rotated into base for production.',
                  truth_usage='Independent offline evaluation only')
    if args.flat:
        result['flat'] = evaluate(args.flat, args.mapping, args.flat_goal)
    (args.output/'heading_fix_metrics.json').write_text(json.dumps(result, indent=2, ensure_ascii=False)+'\n')
    plot(args.before[0], args.after[0], args.output)
    print(json.dumps(result, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
