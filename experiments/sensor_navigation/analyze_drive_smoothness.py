#!/usr/bin/env python3
"""Offline raw-motion comparison; no samples are smoothed or fed into control."""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from visualize_perception import style


def read(folder):
    summary=json.loads((folder/'summary.json').read_text())
    truth=np.genfromtxt(folder/'simulation/truth.csv',delimiter=',',names=True)
    start=summary['goal_sent']-1.
    end=summary['estimated_arrival']-1. if summary['estimated_arrival'] else truth['t'][-1]
    active=(truth['t']>=start)&(truth['t']<=end)
    init=truth['t']<5.
    idle=(truth['t']>=summary['navigation_started']-1.)&(truth['t']<start)
    metrics=dict(run=str(folder),completed=summary['completed'],
        goal_to_arrival_s=end-start if summary['estimated_arrival'] else None,
        maximum_actual_forward_speed_mps=float(truth['vx'][active].max()),
        actual_yaw_range_deg=np.rad2deg([truth['yaw'][active].min(),truth['yaw'][active].max()]).tolist(),
        initialization_height_command_span_m=float(np.ptp(truth['cmd_h'][init])),
        initialization_actual_height_span_m=float(np.ptp(truth['leg_height'][init])),
        idle_height_command_span_m=float(np.ptp(truth['cmd_h'][idle])),
        minimum_actual_leg_height_m=float(truth['leg_height'].min()),
        final_actual_leg_height_m=float(truth['leg_height'][-1]),
        final_actual_speed_mps=float(truth['vx'][-1]),
        contact_samples=int(np.count_nonzero(truth['collision'])),
        truth_subscribers=summary['truth_subscribers'])
    report=folder/'report/evaluation.json'
    if report.exists():
        e=json.loads(report.read_text());metrics.update(independent_navigation_passed=e['passed'],physical_goal_error_m=e['physical_goal_error_m'])
    return summary,truth,metrics


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--before',type=Path,required=True)
    parser.add_argument('--after',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True);style()
    before=read(args.before);after=read(args.after)
    fig,axes=plt.subplots(3,1,figsize=(7.4,6.1),sharex=True,constrained_layout=True)
    for (s,d,m),label,color,ls in [(before,'修改前','#C84B31','--'),(after,'修改后','#0F4C81','-')]:
        for ax,field in zip(axes,['vx','leg_height','yaw']):
            values=np.rad2deg(d[field]) if field=='yaw' else d[field]
            ax.plot(d['t'],values,c=color,ls=ls,lw=1.2 if ls=='--' else 1.7,label=label)
    init_end=min(a[0]['navigation_started']-1. for a in [before,after])
    axes[0].text(init_end/2,.98,'定位初始化',ha='center',va='top',fontsize=8.5,
                 transform=axes[0].get_xaxis_transform())
    for ax in axes:
        ax.axvspan(0,init_end,color='#F3F4F6',alpha=.6,zorder=0)
        ax.axvline(after[0]['goal_sent']-1.,c='#9CA3AF',ls=':',lw=.8)
        ax.grid(c='#E5E7EB',ls='--',lw=.6);ax.legend(fontsize=8.5,loc='best')
    axes[1].axhline(.32,c='#9CA3AF',ls=':',lw=.7)
    axes[0].set_ylabel('实际前进速度 / (m/s)')
    axes[1].set_ylabel('实际腿高 / m')
    axes[2].set_ylabel('实际航向角 / °');axes[2].set_xlabel('仿真时间 / s')
    for ext in ['png','pdf']:fig.savefig(args.output/f'drive_smoothness_comparison.{ext}',dpi=300,bbox_inches='tight')
    plt.close(fig)
    digest=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
    result=dict(before=before[2],after=after[2],same_database=digest(args.before/'map.db')==digest(args.after/'map.db'),
        scope='Independent runs on the same map/scene/goal; initialization and control changed together. '
              'Component tests isolate the motor-controller change. Not a statistical efficiency claim.',
        truth_usage='Offline evaluation/plots only; raw trajectories are not edited or filtered.')
    (args.output/'drive_smoothness_comparison.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
