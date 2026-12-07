#!/usr/bin/env python3
"""Offline stop diagnosis: recorded controller state + independent physical motion."""
import argparse,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from visualize_perception import style,BLUE,ORANGE
ap=argparse.ArgumentParser();ap.add_argument('mapping',type=Path);ap.add_argument('run',type=Path);a=ap.parse_args();out=a.run/'report';out.mkdir(exist_ok=True);style()
rows=[r for r in json.loads((a.run/'observations.json').read_text()) if 'map_pose'in r];t=np.array([r['t']-1 for r in rows]);truth=np.genfromtxt(a.run/'simulation/truth.csv',delimiter=',',names=True);mapping=np.genfromtxt(a.mapping/'simulation/truth.csv',delimiter=',',names=True);goal=json.loads((a.mapping/'recorded_goal.json').read_text());summary=json.loads((a.run/'summary.json').read_text());gt=np.array([np.interp(goal['source_stamp']-1,mapping['t'],mapping[k]) for k in ['x','y']]);estimated=np.linalg.norm(np.array([r['map_pose'][:2] for r in rows])-goal['pose'][:2],axis=1);physical=np.hypot(np.interp(t,truth['t'],truth['x'])-gt[0],np.interp(t,truth['t'],truth['y'])-gt[1]);arrival=summary['estimated_arrival']-1
interp=lambda key,when:float(np.interp(when,truth['t'],truth[key]))
start=int(np.argmin(abs(t-arrival)));resume=next((i for i in range(start+1,len(rows)) if rows[i].get('control_state')=='TRACKING'),None)
result={'arrival_time_s':arrival,'physical_distance_at_arrival_m':float(np.hypot(interp('x',arrival)-gt[0],interp('y',arrival)-gt[1])),'estimated_distance_at_arrival_m':float(estimated[start]),'physical_speed_at_arrival_mps':interp('vx',arrival),'physical_yaw_rate_at_arrival_radps':interp('wz',arrival),'tracking_resumed_time_s':float(t[resume]) if resume else None,'tracking_resumed_after_s':float(t[resume]-arrival) if resume else None,'final_physical_distance_m':float(np.hypot(truth['x'][-1]-gt[0],truth['y'][-1]-gt[1])),'final_estimated_distance_m':float(estimated[-1]),'final_control_state':rows[-1].get('control_state'),'final_planner_state':rows[-1].get('planner_state'),'evaluation_only':'Truth is read ONLY by offline analysis; no estimator/control input'}
(out/'native_stop_diagnosis.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
fig,axes=plt.subplots(4,1,figsize=(8,8),sharex=True,constrained_layout=True)
for ax in axes:
 ax.grid(c='#E5E7EB',ls='--',lw=.6);ax.axvline(arrival,c='#6B7280',ls=':',lw=1)
 if resume:ax.axvspan(arrival,t[resume],color='#DBEAFE',alpha=.4,zorder=0)
axes[0].plot(t,[r.get('cmd_vx',0) for r in rows],c=ORANGE,ls='--',label='前进指令');axes[0].plot(truth['t'],truth['vx'],c=BLUE,label='物理速度（离线评价）');axes[0].set_ylabel('速度 / (m/s)');axes[0].legend(loc='upper right');axes[0].annotate(f'到达报告时速度 {result["physical_speed_at_arrival_mps"]:.3f} m/s',xy=(arrival,result['physical_speed_at_arrival_mps']),xytext=(arrival-4.8,.42),arrowprops=dict(arrowstyle='->',color=BLUE),fontsize=8)
axes[1].plot(t,estimated,c=BLUE,label='地图系估计目标距离');axes[1].plot(t,physical,c='#6B7280',ls='--',label='真实目标距离（离线评价）');axes[1].axhline(.25,c=ORANGE,ls=':',lw=1,label='独立终点误差阈值');axes[1].set_ylim(-.03,max(physical[t>=arrival-6])*1.12);axes[1].set_ylabel('目标距离 / m');axes[1].legend(loc='upper right')
axes[2].plot(t,[r.get('cmd_wz',0) for r in rows],c=ORANGE,ls='--',label='转向指令');axes[2].plot(truth['t'],truth['wz'],c=BLUE,label='物理偏航角速度');axes[2].set_ylabel('角速度 / (rad/s)');axes[2].legend(loc='upper left')
states={'TRACKING':0,'LOWERING':1,'GOAL_BRAKING':2,'GOAL_REACHED':3};values=[states.get(r.get('control_state'),np.nan) for r in rows];axes[3].step(t,values,c=BLUE,where='post',label='控制器状态');axes[3].set_yticks([0,1,2,3],['跟踪','降身','制动','到达保持']);axes[3].set_ylim(-.3,3.4);axes[3].set_ylabel('控制状态');axes[3].set_xlabel('仿真时间 / s');axes[3].set_xlim(max(t[0],arrival-6),t[-1]);axes[3].legend(loc='upper left')
for extension in ['png','pdf']:fig.savefig(out/f'native_stop_diagnosis.{extension}',dpi=300,bbox_inches='tight')
print(json.dumps(result,ensure_ascii=False,indent=2))
