#!/usr/bin/env python3
"""Trace-backed preview only; never modifies thesis or simulation/control inputs."""
# Resolve shared experiment helpers from both canonical and legacy entry points.
import sys as _experiment_sys
from pathlib import Path as _ExperimentPath
_experiment_sys.path.insert(0, str(_ExperimentPath(__file__).resolve().parents[1] / "common"))
from experiment_paths import ROOT as EXPERIMENT_CORE_ROOT, PLANNER_ROOT, configure_imports
configure_imports()

import argparse,json,sys,os
from pathlib import Path
os.environ.setdefault('MUJOCO_GL','egl')
import numpy as np
from PIL import Image,ImageDraw
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=EXPERIMENT_CORE_ROOT;TOOLS=Path(__file__).resolve().parent
sys.path.insert(0,str(TOOLS));sys.path.insert(0,str(ROOT/'experiments/sensor_navigation'))
from render_pointcloud_interaction import Render as PaperRender
from visualize_perception import style
from report_multi_encounter import load_trace
p=argparse.ArgumentParser();p.add_argument('run',type=Path);p.add_argument('--output',type=Path,required=True);p.add_argument('--slash-root',type=Path,default=Path('/slash_reference') if Path('/slash_reference').exists() else ROOT.parent/'slash_robot_control');a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
s=json.loads((a.run/'summary.json').read_text());tr=load_trace(a.run);rows=tr['poses']
t=np.array([r['t'] for r in rows]);xy=np.array([r['pose'][:2] for r in rows]);h=np.array([r['base_z']-.0322 for r in rows]);goal=s.get('goal_sent_at',0.)
# Event selection fixed from route geometry; do not choose the best-looking trial.
t1=s.get('encounter_onset',{}).get('t',t[0])+2.5
i1=int(np.argmin(abs(t-t1)));i2=int(np.argmin(np.linalg.norm(xy-[4.,1.25],axis=1)))
i3=int(np.argmin(np.linalg.norm(xy-[4.,2.5],axis=1)));i4=len(rows)-1
indices=[i1,i2,i3,i4];times=t[indices]
titles=['首次动态交互','转弯后避障' if xy[:,1].max()>.8 else '转角处停止','降身通过横梁' if s.get('height_validation',{}).get('beam_crossed') else ('横梁前受阻' if xy[:,1].max()>1.5 else '横梁路段未进入'),'恢复高度并到达' if s.get('combined_pass') else ('终点停车（未回升）' if s.get('position_stop_time') else '最终状态（未到达）')]
(a.output/'stage_selection.json').write_text(json.dumps({'times':times.tolist(),'indices':indices,'titles':titles,'combined_pass':s.get('combined_pass'),'selection':'First predeclared trial; onset+2.5s, closest to (4,1.25), closest to (4,2.5), final recorded state.'},ensure_ascii=False,indent=2)+'\n')
style();renderer=PaperRender(a.run,a.slash_root);renderer.camera.distance=11.3;renderer.camera.elevation=-58;renderer.camera.lookat[:]=[2.,1.8,.1]
try:
    fig,axes=plt.subplots(1,4,figsize=(14,3.8),constrained_layout=True)
    for i,(ax,ti,title) in enumerate(zip(axes,times,titles)):
        image,_=renderer.image(float(ti),i+1,title,clean=True,show_prediction=i<3)
        image=image.crop((220,30,1580,1080));image.save(a.output/f'process_{i+1}.png',dpi=(300,300))
        ax.imshow(image);ax.axis('off');ax.text(.5,-.035,f'({chr(97+i)}) {title}',transform=ax.transAxes,ha='center',va='top',fontsize=10.5)
    for ext in ['png','pdf']:fig.savefig(a.output/f'indoor_four_stages.{ext}',dpi=300,bbox_inches='tight')
    plt.close(fig)
    # Keep a compact interaction replay. A failed long stationary tail is shown
    # in full in the temporal plot and explicitly identified here, not relabelled success.
    end=min(t[-1],s.get('position_stop_time',65.)+5.) if not s.get('combined_pass') else t[-1]
    frames=[]
    for ti in np.linspace(t[0],end,75):
        im,actual=renderer.image(float(ti),0,'',clean=True,show_prediction=True)
        im=im.resize((900,550));draw=ImageDraw.Draw(im);draw.rectangle((0,0,900,26),fill='white')
        row=min(rows,key=lambda r:abs(r['t']-actual))
        draw.text((10,7),f'Kinematic/ideal-pose replay | t={actual-goal:.1f}s | leg={row["base_z"]-.0322:.3f}m | {row["status"]}',fill='black')
        frames.append(im)
    frames[0].save(a.output/'indoor_navigation.gif',save_all=True,append_images=frames[1:],duration=140,loop=0)
finally:renderer.renderer.close()
fig,axes=plt.subplots(4,1,figsize=(8,7),sharex=True,constrained_layout=True)
axes[0].plot(t-goal,[r['v'] for r in rows],color='#0F4C81',lw=1.5);axes[0].set_ylabel('速度 / (m/s)')
axes[1].plot(t-goal,h,color='#0F4C81',lw=1.5,label='实际腿高');axes[1].plot(t-goal,[r['height_target']-.0322 for r in rows],color='#C84B31',ls='--',lw=1,label='目标腿高');axes[1].axhline(.25,color='#9CA3AF',ls=':',lw=.8);axes[1].set_ylabel('腿高 / m');axes[1].set_ylim(.13,.27);axes[1].axhline(.14,color='#9CA3AF',ls='--',lw=.7);axes[1].legend(fontsize=8.5)
axes[2].plot(t-goal,[r['clearance'] for r in rows],color='#0F4C81',lw=1.3,label='水平实体净距');axes[2].axhline(0,color='#C84B31',ls='--',lw=.8);axes[2].set_ylabel('净距 / m')
beam=np.array([np.nan if r.get('beam_margin') is None else r['beam_margin'] for r in rows]);
if np.isfinite(beam).any():axes[2].plot(t-goal,beam,color='#D49436',lw=1.5,label='梁下垂直净空')
axes[2].legend(fontsize=8.5)
states=list(dict.fromkeys(r['status'] for r in rows));codes=[states.index(r['status']) for r in rows];axes[3].step(t-goal,codes,where='post',color='#0F4C81',lw=1.2);labels={'':'初始化','WAIT_ODOM':'等待里程计','WAIT_MAP':'等待地图','WAIT_STATIC_PRIOR':'等待底图','IDLE':'空闲','LOWERING':'降身','TRACKING':'跟踪','DYNAMIC_WAIT':'动态等待','DYNAMIC_SHIELD':'动态保护','GOAL_REACHED':'局部段完成','ALIGNING':'转向'};axes[3].set_yticks(range(len(states)),[labels.get(k,k) for k in states],fontsize=8);axes[3].set_ylabel('控制状态');axes[3].set_xlabel('目标下发后时间 / s')
for ax in axes:
    ax.grid(color='#E5E7EB',ls='--',lw=.6)
    for ti in times:ax.axvline(ti-goal,color='#9CA3AF',ls=':',lw=.7)
for ext in ['png','pdf']:fig.savefig(a.output/f'indoor_response.{ext}',dpi=300,bbox_inches='tight')
axes[-1].set_xlim(-3.,min(70.,t[-1]-goal))
for ext in ['png','pdf']:fig.savefig(a.output/f'indoor_response_first70s.{ext}',dpi=300,bbox_inches='tight')
plt.close(fig)
print(a.output)
