#!/usr/bin/env python3
"""Offline, identical criteria for all height policies; retains every run."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from visualize_perception import style

COLORS = {'adaptive': '#0F4C81', 'fixed_nominal': '#C84B31', 'fixed_low': '#0D9488'}
LABELS = {'adaptive': '自适应高度', 'fixed_nominal': '固定正常高度', 'fixed_low': '固定低姿态'}
LINES = {'adaptive': ('-', 1.8), 'fixed_nominal': (':', 1.3), 'fixed_low': ('-.', 1.5)}


def height_diagnosis(run, out):
    rows = json.loads((run / 'observations.json').read_text())
    t = np.array([r['t'] - 1 for r in rows])
    visual = np.array([r.get('/realsense/height_above_ground', np.nan) for r in rows])
    truth = np.genfromtxt(run / 'simulation/truth.csv', delimiter=',', names=True)
    physical = np.interp(t, truth['t'], truth['base_z'])
    valid = np.isfinite(visual)
    fig, axes = plt.subplots(2, 1, figsize=(7.1, 4.3), sharex=True, constrained_layout=True)
    axes[0].plot(t, physical, c=COLORS['adaptive'], lw=1.8, label='物理机身离地高度（离线）')
    axes[0].plot(t, visual, c=COLORS['fixed_nominal'], lw=1.1, ls='--', label='视觉离地高度估计')
    axes[0].set_ylabel('机身高度 / m')
    axes[0].legend(loc='upper left')
    axes[1].plot(t, visual - physical, c=COLORS['fixed_nominal'], lw=1.1)
    axes[1].axhline(0, c='#6B7280', lw=.8)
    axes[1].set(xlabel='仿真时间 / s', ylabel='高度估计误差 / m')
    for ax in axes:
        ax.grid(c='#E5E7EB', ls='--', lw=.6)
    for ext in ['png', 'pdf']:
        fig.savefig(out / f'height_estimation_diagnosis.{ext}', dpi=300, bbox_inches='tight')
    plt.close(fig)
    return {'visual_height_rmse_m': float(np.sqrt(np.mean((visual[valid] - physical[valid]) ** 2))),
            'comparison': 'base_link physical height vs map-ground/TF estimate, not leg length',
            'truth_usage': 'Offline only; visual estimate is not replaced or smoothed'}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('suite', type=Path)
    ap.add_argument('--mapping', type=Path, help='Override the recorded map path across host/container mounts')
    args = ap.parse_args()
    suite = args.suite
    frozen = json.loads((suite / 'protocol.json').read_text())
    cfg = frozen['protocol']
    mapping = args.mapping or Path(frozen['mapping'])
    if not mapping.exists() and str(mapping).startswith('/repo/'):
        mapping = Path(__file__).resolve().parents[2] / mapping.relative_to('/repo')
    goal = json.loads((mapping / 'recorded_goal.json').read_text())
    survey = np.genfromtxt(mapping / 'simulation/truth.csv', delimiter=',', names=True)
    target = np.array([np.interp(goal['source_stamp'] - 1, survey['t'], survey[k]) for k in ['x', 'y']])
    out = suite / 'report'
    out.mkdir(exist_ok=True)
    style()
    fig, axes = plt.subplots(2, 2, figsize=(9, 6), constrained_layout=True)
    results = []
    for policy in cfg['policies']:
        for repeat in range(1, cfg['repeats'] + 1):
            run = suite / f'{policy}_{repeat}'
            if not (run / 'summary.json').exists():
                results.append(dict(policy=policy, repeat=repeat, execution_error='missing summary'))
                continue
            s = json.loads((run / 'summary.json').read_text())
            truth = np.genfromtxt(run / 'simulation/truth.csv', delimiter=',', names=True)
            goal_time = (s['goal_sent'] or 1) - 1
            t = truth['t'] - goal_time
            active = t >= 0
            # Same conservative cylindrical envelope as the planner. This is an
            # envelope clearance, not a claim to exact mesh-to-beam distance.
            under = active & (truth['x'] + .43 >= 2.5) & (truth['x'] - .43 <= 3.2)
            clearance = float(np.min(cfg['beam_clearance_m'] - truth['base_z'][under] - .34)) if under.any() else None
            contacts = int(np.count_nonzero(truth['collision'][active]))
            final_error = float(np.hypot(truth['x'][-1] - target[0], truth['y'][-1] - target[1]))
            traversed = bool(np.max(truth['x'][active]) > 3.2 + .43)
            nominal_final = bool(abs(truth['leg_height'][-1] - cfg['nominal_leg_height_m']) <= cfg['height_recovery_tolerance_m'])
            restored = bool(traversed and nominal_final and np.min(truth['leg_height'][active]) < cfg['nominal_leg_height_m'] - .03)
            stopped = bool(s['last'].get('control_state') == 'GOAL_REACHED' and
                           abs(s['last'].get('cmd_vx', 1)) < .01 and abs(s['last'].get('cmd_wz', 1)) < .01 and
                           abs(truth['vx'][-1]) < .03 and abs(truth['wz'][-1]) < .05)
            map_unchanged = hashlib.sha256((run / 'map.db').read_bytes()).hexdigest() == frozen['map_sha256']
            minimum = float(np.min(truth['leg_height'][active]))
            safe = bool(contacts == 0 and minimum >= cfg['minimum_leg_height_m'] and
                        (clearance is None or clearance >= cfg['required_clearance_m']))
            beam_passage = bool(traversed and safe and map_unchanged and not s['truth_subscribers'])
            transit = bool(beam_passage and stopped and final_error <= cfg['goal_tolerance_m'])
            r = dict(policy=policy, repeat=repeat, transit_success=transit, height_recovered=restored,
                     safe_beam_passage=beam_passage, nominal_height_at_end=nominal_final,
                     full_task_success=bool(transit and restored), traversed=traversed,
                     arrival_s=(s['estimated_arrival'] - s['goal_sent']) if s['estimated_arrival'] else None,
                     final_goal_error_m=final_error, min_envelope_clearance_m=clearance,
                     min_leg_height_m=minimum, contact_samples=contacts,
                     final_leg_height_m=float(truth['leg_height'][-1]), final_speed_mps=float(truth['vx'][-1]),
                     stopped=stopped, map_unchanged=map_unchanged,
                     controller=s['last'].get('control_state'), planner=s['last'].get('planner_state'),
                     abort_reason=s.get('aborted'))
            results.append(r)
            color = COLORS[policy]
            label = LABELS[policy] if repeat == 1 else '_nolegend_'
            for ax, x, y in [(axes[0, 0], truth['x'][active], truth['base_z'][active] + .34),
                              (axes[0, 1], t[active], truth['leg_height'][active]),
                              (axes[1, 0], t[active], truth['cmd_vx'][active]),
                              (axes[1, 1], t[active], truth['wz'][active])]:
                pattern, width = LINES[policy]
                ax.plot(x, y, c=color, lw=width if repeat == 1 else .8 * width,
                        ls=pattern, alpha=1 if repeat == 1 else .55, label=label)
            if policy == 'fixed_nominal' and repeat == 1 and not traversed:
                x0=float(truth['x'][active][-1]);z0=float(truth['base_z'][active][-1]+.34)
                axes[0, 0].scatter([x0], [z0], c=color, s=14, zorder=5)
                axes[0, 0].annotate('未进入通道', xy=(x0,z0), xytext=(x0+.42,z0-.008),
                                    fontsize=8, color=color, arrowprops=dict(arrowstyle='->',color=color,lw=.7))
            if policy == 'adaptive' and repeat == 1:
                r['height_diagnosis'] = height_diagnosis(run, out)
    axes[0, 0].plot([2.5, 3.2], [cfg['beam_clearance_m']] * 2, c='#374151', lw=5, label='梁底')
    axes[0, 0].set(xlabel='前进位置 / m', ylabel='保守包络顶部高度 / m')
    axes[0, 1].axhline(cfg['nominal_leg_height_m'], c='#9CA3AF', lw=.7, ls=':')
    axes[0, 1].set(xlabel='目标下发后的时间 / s', ylabel='FK 腿高 / m')
    axes[1, 0].set(xlabel='目标下发后的时间 / s', ylabel='前进指令 / (m/s)')
    axes[1, 1].set(xlabel='目标下发后的时间 / s', ylabel='实际角速度 / (rad/s)')
    for ax in axes.flat:
        ax.grid(c='#E5E7EB', ls='--', lw=.6)
    axes[0, 0].legend(fontsize=7)
    axes[0, 1].legend(fontsize=7)
    for ext in ['png', 'pdf']:
        fig.savefig(out / f'low_beam_comparison.{ext}', dpi=300, bbox_inches='tight')
    plt.close(fig)
    (out / 'results.json').write_text(json.dumps(results, indent=2, ensure_ascii=False))
    (out / 'analysis_notes.json').write_text(json.dumps({
        'analysis_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        'line_convention': 'Blue solid: adaptive; brick dotted: nominal fixed; teal dash-dot: low fixed. Dark/thicker: repeat 1; lighter/thinner: repeat 2.',
        'safety_scope': 'Conservative planning envelope plus actual contact logs; 0.68 m beam does not imply the CAD needs crouching at nominal height.',
        'geometry': 'Beam x=[2.5,3.2] m, radius=0.43 m, envelope top=physical base_z+0.34 m',
        'truth_usage': 'Offline only',
    }, ensure_ascii=False, indent=2))
    scalar_results = [{k: v for k, v in r.items() if k != 'height_diagnosis'} for r in results]
    fields = list(dict.fromkeys(k for r in scalar_results for k in r))
    with (out / 'results.csv').open('w') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(scalar_results)
    print(json.dumps(results, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
