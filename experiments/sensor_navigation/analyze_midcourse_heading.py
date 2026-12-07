#!/usr/bin/env python3
"""Diagnose geometry -> tracking target -> yaw command -> physical yaw.

This is an offline evaluator, never imported by navigation. Truth is only used
for independent response/pose-error checks. Curves come from recorded Bspline
messages, not reconstructed from the physical path or assumed scene geometry.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from scipy.interpolate import BSpline


def load(path):
    return json.loads(path.read_text())


def geometry(record):
    points = np.asarray(record['points'])
    degree = record['order']
    knots = np.asarray(record['knots'])
    curve = BSpline(knots, points, degree)
    time = np.linspace(knots[degree], knots[-degree-1], 1000)
    xyz = curve(time)
    velocity = curve(time, 1)
    chord = xyz[-1,:2]-xyz[0,:2]
    length = np.linalg.norm(chord)
    if length < .01:
        return None
    forward = chord/length
    left = np.array([-forward[1], forward[0]])
    local = np.column_stack(((xyz[:,:2]-xyz[0,:2])@forward,
                             (xyz[:,:2]-xyz[0,:2])@left))
    moving = np.linalg.norm(velocity[:,:2], axis=1) > .03
    relative_heading = np.arctan2(velocity[moving,:2]@left, velocity[moving,:2]@forward)
    return dict(traj_id=record['traj_id'], received=record['received'],
                height_range_m=float(np.ptp(points[:,2])),
                max_lateral_deviation_m=float(np.max(np.abs(local[:,1]))),
                max_tangent_deviation_deg=float(np.rad2deg(np.max(abs(relative_heading)))) if moving.any() else None,
                chord_length_m=float(length), local=local, xyz=xyz)


def audit(folder):
    summary = load(folder/'summary.json')
    raw_diagnostics = load(folder/'tracking_diagnostics.json')
    # Retain raw records on disk; exclude other clocks/tasks from the audit.
    # An earlier CTest domain-setting bug exposed a preliminary run to test diagnostics.
    raw_truth = np.genfromtxt(folder/'simulation/truth.csv', delimiter=',', names=True)
    diagnostics = [r for r in raw_diagnostics if raw_truth['t'][0] <= r['stamp']-1. <= raw_truth['t'][-1]]
    records = load(folder/'trajectories.json')
    geometries = [g for r in records if (g := geometry(r)) is not None]
    zero_horizontal = []
    for r in records:
        points = np.asarray(r['points'])
        if np.sum(np.linalg.norm(np.diff(points[:,:2], axis=0), axis=1)) <= 1e-6:
            zero_horizontal.append(dict(traj_id=r['traj_id'], received=r['received'],
                kind='hold' if np.ptp(points[:,2]) <= 1e-6 else 'height_only'))
    zero_ids = {r['traj_id'] for r in zero_horizontal}
    zero_events = [r for r in diagnostics if r['traj_id'] in zero_ids]
    truth = np.genfromtxt(folder/'simulation/truth.csv', delimiter=',', names=True)
    start = summary['goal_sent']-1.
    end = summary['estimated_arrival']-1. if summary['estimated_arrival'] else truth['t'][-1]
    active = (truth['t'] >= start) & (truth['t'] <= end)
    t = np.array([r['stamp']-1. for r in diagnostics])
    command = np.array([r['cmd_w'] for r in diagnostics])
    actual_t = truth['t'][active]
    actual_w = truth['wz'][active]
    # Find a physical response lag; this is a diagnostic, never a compensator.
    fits = []
    for lag in np.linspace(0., .25, 26):
        predicted = np.interp(actual_t-lag, t, command)
        fits.append((float(np.sqrt(np.mean((predicted-actual_w)**2))), float(lag), predicted))
    rmse, lag, predicted = min(fits, key=lambda item:item[0])
    correlation = float(np.corrcoef(predicted, actual_w)[0,1]) if np.std(actual_w) > 1e-8 else None
    observations = load(folder/'observations.json')
    ot = np.array([r['t']-1. for r in observations])
    xy = np.array([r['world_pose'][:2] for r in observations])
    q = np.array([r['world_pose'][3:] for r in observations])
    yaw = np.arctan2(2*(q[:,3]*q[:,2]+q[:,0]*q[:,1]), 1-2*(q[:,1]**2+q[:,2]**2))
    tyaw = np.interp(ot, truth['t'], truth['yaw'])
    offset = tyaw[0]-yaw[0]
    rotation = np.array([[np.cos(offset),-np.sin(offset)],[np.sin(offset),np.cos(offset)]])
    true_xy = np.column_stack([np.interp(ot,truth['t'],truth[k]) for k in ['x','y']])
    aligned = (xy-xy[0])@rotation.T+true_xy[0]
    oa = (ot >= start) & (ot <= end)
    pose_error = np.linalg.norm(aligned-true_xy, axis=1)
    moving_geometries = [g for g in geometries if g['received']-1. <= end]
    worst = max(moving_geometries, key=lambda g:g['max_lateral_deviation_m'])
    metrics = dict(run=str(folder), completed=summary['completed'],
                   excluded_diagnostic_rows=len(raw_diagnostics)-len(diagnostics),
                   goal_to_arrival_s=end-start if summary['estimated_arrival'] else None,
                   trajectories=len(geometries),
                   max_planned_lateral_deviation_m=worst['max_lateral_deviation_m'],
                   worst_geometry_traj_id=worst['traj_id'],
                   body_yaw_min_deg=float(np.rad2deg(truth['yaw'][active].min())),
                   body_yaw_max_deg=float(np.rad2deg(truth['yaw'][active].max())),
                   body_yaw_travel_deg=float(np.rad2deg(np.sum(.5*(abs(truth['wz'][1:])+abs(truth['wz'][:-1]))*
                        np.diff(truth['t'])*((truth['t'][1:]>=start)&(truth['t'][1:]<=end))))),
                   command_actual_best_lag_s=lag, command_actual_rmse_radps=rmse,
                   command_actual_correlation=correlation,
                   aligned_vio_xy_rmse_m=float(np.sqrt(np.mean(pose_error[oa]**2))),
                   aligned_vio_xy_max_error_m=float(pose_error[oa].max()),
                   zero_horizontal_references=zero_horizontal,
                   zero_horizontal_peak_abs_cmd_w_radps=max((abs(r['cmd_w']) for r in zero_events), default=None),
                   zero_horizontal_large_turn_samples=sum(abs(r['cmd_w'])>.25 for r in zero_events),
                   contacts=int(np.count_nonzero(truth['collision'])),
                   height_contacts=int(np.count_nonzero(truth['height_contact'])),
                   min_leg_height_m=float(truth['leg_height'].min()),
                   truth_subscribers=summary['truth_subscribers'],
                   per_trajectory=[{k:v for k,v in g.items() if k not in ['local','xyz']} for g in geometries])
    # Locate actual large-turn requests and retain their causal inputs.
    events = [r for r in diagnostics if abs(r['cmd_w'])>.25 and r['state']=='TRACKING']
    metrics['large_turn_events'] = events
    return metrics, worst, truth, summary


def plot(before, after, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from visualize_perception import style
    style()
    fig, axes = plt.subplots(2,2,figsize=(8.2,5.6), constrained_layout=True)
    length = max(before[1]['chord_length_m'],after[1]['chord_length_m'])
    end = max((a[3]['estimated_arrival']-a[3]['goal_sent'] if a[3]['estimated_arrival']
               else a[2]['t'][-1]-(a[3]['goal_sent']-1.)) for a in [before,after])+4
    for col, (data,label,color) in enumerate([(before,'修复前','#C84B31'),(after,'修复后','#0F4C81')]):
        metrics, curve, truth, summary = data
        x,y = curve['local'].T
        axes[0,col].axhline(0., c='#9CA3AF', ls='--', lw=.9, label='起终点连线')
        axes[0,col].plot(x,y,c=color,lw=1.8,label=f"轨迹 {curve['traj_id']}")
        axes[0,col].scatter([x[0],x[-1]],[y[0],y[-1]],c=color,s=15,zorder=3)
        axes[0,col].set(xlim=(-.03,length+.05),ylim=(-.23,.23),
                        xlabel='沿起终点连线距离 / m',ylabel='横向偏离 / m')
        axes[0,col].set_title(label+'：横向偏离最大的规划轨迹',fontsize=9.5)
        axes[0,col].legend(fontsize=8)
        start=summary['goal_sent']-1.
        active=truth['t']>=start
        axes[1,col].plot(truth['t'][active]-start,np.rad2deg(truth['yaw'][active]),c=color,lw=1.6,label='实际航向角')
        height=axes[1,col].twinx()
        height.plot(truth['t'][active]-start,truth['leg_height'][active],c='#D49436',ls='--',lw=1.2,label='实际腿高')
        height.set(ylim=(.14,.35),ylabel='腿高 / m')
        height.tick_params(labelsize=8)
        axes[1,col].set(xlim=(0.,end),ylim=(-32.,32.),xlabel='目标下发后时间 / s',ylabel='实际航向角 / °')
        if summary['estimated_arrival'] is not None:
            axes[1,col].axvline(summary['estimated_arrival']-summary['goal_sent'],c='#9CA3AF',ls=':',lw=.8)
        axes[1,col].legend(loc='upper left',fontsize=8)
        height.legend(loc='upper right',fontsize=8)
        for ax in axes[:,col]:
            ax.grid(c='#E5E7EB',ls='--',lw=.6)
    for ext in ['png','pdf']:
        fig.savefig(output/f'midcourse_heading_audit.{ext}',dpi=300,bbox_inches='tight')
    plt.close(fig)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--before',type=Path,nargs='+',required=True)
    parser.add_argument('--after',type=Path,nargs='+',required=True)
    parser.add_argument('--geometry-only',type=Path,nargs='*',default=[])
    parser.add_argument('--extra-runs',type=Path,nargs='*',default=[])
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    before=[audit(p) for p in args.before];after=[audit(p) for p in args.after]
    result=dict(before=[a[0] for a in before],after=[a[0] for a in after],
        scope='Independent runs, identical saved map/calibration/speed/safety settings. '
              'Validated height-aware geometry simplification, zero-horizontal reference semantics, incomplete braking recovery and diagnostics differ.',
        pose_alignment='Fixed first-pose translation/yaw registration for offline VIO error only.')
    if args.geometry_only:
        result['geometry_only'] = [audit(p)[0] for p in args.geometry_only]
    if args.extra_runs:
        result['additional_trials'] = [audit(p)[0] for p in args.extra_runs]
    (args.output/'midcourse_heading_audit.json').write_text(json.dumps(result,indent=2)+'\n')
    plot(before[0],after[0],args.output)
    for label,values in [('before',before),('after',after)]:
        for a in values:
            print(label,{k:v for k,v in a[0].items() if k not in ['per_trajectory','large_turn_events']})


if __name__=='__main__':main()
