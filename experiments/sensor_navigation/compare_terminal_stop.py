#!/usr/bin/env python3
"""Offline before/after traces, aligned to each run's first arrival report."""
import argparse,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from visualize_perception import style,BLUE
ap=argparse.ArgumentParser();ap.add_argument('before',type=Path);ap.add_argument('after',type=Path);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();a.output.mkdir(parents=True,exist_ok=True);style()
fig,axes=plt.subplots(3,1,figsize=(7.5,6.7),sharex=False,constrained_layout=True);metrics={}
for folder,label,color,ls in [(a.before,'修复前','#C84B31','--'),(a.after,'修复后',BLUE,'-')]:
 summary=json.loads((folder/'summary.json').read_text());arrival=summary['estimated_arrival']-1
 truth=np.genfromtxt(folder/'simulation/truth.csv',delimiter=',',names=True);rows=[r for r in json.loads((folder/'observations.json').read_text()) if 'map_pose'in r];t=np.array([r['t']-1 for r in rows]);e=json.loads((folder/'report/evaluation.json').read_text())
 axes[0].plot(truth['t']-arrival,truth['vx'],color=color,ls=ls,lw=1.6,label=label)
 axes[1].plot(t-arrival,[r.get('cmd_wz',0) for r in rows],color=color,ls=ls,lw=1.6,label=label)
 # Reuse independent evaluation goal correspondence; never use simulation geometry.
 md=json.loads((folder/'report/native_stop_diagnosis.json').read_text())
 metrics[label]={'physical_speed_at_arrival_mps':md['physical_speed_at_arrival_mps'],'final_physical_goal_error_m':e['physical_goal_error_m'],'tracking_resumed':md['tracking_resumed_time_s'] is not None,'native_stop_passed':e['passed'],'goal_to_arrival_s':e['estimated_arrival_time_s']-e['goal_sent_time_s']}
for ax in axes[:2]:ax.grid(c='#E5E7EB',ls='--',lw=.6);ax.axvline(0,c='#6B7280',ls=':',lw=.8);ax.set_xlim(-6,4);ax.legend()
# The scalar comparison uses a separate categorical axis, not the shared time scale.
axes[2].set_axisbelow(True)
for label,color in [('修复前','#C84B31'),('修复后',BLUE)]:
 value=metrics[label]['final_physical_goal_error_m'];axes[2].bar(label,value,color=color,width=.5);axes[2].text(label,value+.008,f'{value:.3f}',ha='center',fontsize=9)
axes[0].set_ylabel('实际速度 / (m/s)');axes[1].set_ylabel('转向指令 / (rad/s)');axes[1].set_xlabel('相对各自到达报告时刻 / s');axes[2].set_ylabel('终点误差 / m');axes[2].axhline(.25,c='#6B7280',ls=':',lw=.8,label='原定阈值 0.25 m');axes[2].legend(loc='upper right');axes[2].set_ylim(0,.36);axes[2].grid(axis='y',c='#E5E7EB',ls='--',lw=.6)
for ext in ['png','pdf']:fig.savefig(a.output/f'terminal_stop_comparison.{ext}',dpi=300,bbox_inches='tight')
(a.output/'terminal_stop_comparison.json').write_text(json.dumps(metrics,ensure_ascii=False,indent=2));print(json.dumps(metrics,ensure_ascii=False,indent=2))
