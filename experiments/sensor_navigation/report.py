#!/usr/bin/env python3
"""Independent offline evaluation and views. Never imported by any control process."""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from PIL import Image
BLUE='#0F4C81';ORANGE='#EA580C';GRAY='#9CA3AF'
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def interpolate(data,t,key):return np.interp(t,data['t'],data[key])
def yaw(q):return np.arctan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]**2+q[2]**2))
def main():
 ap=argparse.ArgumentParser();ap.add_argument('mapping',type=Path);ap.add_argument('navigation',type=Path);ap.add_argument('--output',type=Path);ap.add_argument('--gif',action='store_true');a=ap.parse_args();out=a.output or a.navigation/'report';out.mkdir(exist_ok=True,parents=True)
 m=json.loads((a.mapping/'summary.json').read_text());n=json.loads((a.navigation/'summary.json').read_text());goal=json.loads((a.mapping/'recorded_goal.json').read_text())
 mapping=json.loads((a.mapping/'observations.json').read_text());rows=[r for r in json.loads((a.navigation/'observations.json').read_text()) if 'map_pose'in r]
 truth=np.genfromtxt(a.navigation/'simulation/truth.csv',delimiter=',',names=True);mt=np.genfromtxt(a.mapping/'simulation/truth.csv',delimiter=',',names=True)
 t=np.array([r['t']-1 for r in rows]);path=np.array([r['map_pose'][:2] for r in rows]);h_true=interpolate(truth,t,'base_z');leg_true=interpolate(truth,t,'leg_height')
 measured_h=np.array([r.get('/realsense/height_above_ground',np.nan) for r in rows]);h_cmd=np.array([r.get('leg_height_cmd',np.nan) for r in rows]);vx=np.array([r.get('cmd_vx',0) for r in rows])
 stamp=goal.get('source_stamp')
 if stamp is None:
  candidates=[r for r in mapping if 'map_pose'in r and 24.<r['t']<26.];stamp=min(candidates,key=lambda r:np.linalg.norm(np.array(r['map_pose'])-goal['pose']))['t']
 physical_goal=np.array([interpolate(mt,stamp-1,'x'),interpolate(mt,stamp-1,'y')])
 physical_distance=np.hypot(interpolate(truth,t,'x')-physical_goal[0],interpolate(truth,t,'y')-physical_goal[1]);estimated_distance=np.linalg.norm(path-np.array(goal['pose'][:2]),axis=1)
 final_error=float(np.hypot(truth['x'][-1]-physical_goal[0],truth['y'][-1]-physical_goal[1]));contacts=int(np.count_nonzero(truth['collision']));finite=np.isfinite(measured_h)
 tolerance=.25;main_map=digest(a.mapping/'map.db');local_map=digest(a.navigation/'map.db')
 stats=dict(mapping_nodes=m.get('database_node_count'),mapping_loop_matches=m.get('map_matches'),localization_matches=n.get('map_matches'),first_localization_time_s=min((r['t']-1 for r in json.loads((a.navigation/'map_matches.json').read_text())),default=None),
  estimated_arrival_time_s=n.get('estimated_arrival')-1 if n.get('estimated_arrival') else None,goal_sent_time_s=n.get('goal_sent')-1 if n.get('goal_sent') else None,
  physical_goal_error_m=final_error,physical_goal_tolerance_m=tolerance,contact_samples=contacts,height_contact_samples=int(np.count_nonzero(truth['height_contact'])) if 'height_contact'in truth.dtype.names else None,
  minimum_physical_leg_height_m=float(np.min(truth['leg_height'])),maximum_physical_leg_height_m=float(np.max(truth['leg_height'])),
  visual_height_rmse_m=float(np.sqrt(np.mean((measured_h[finite]-h_true[finite])**2))) if np.any(finite) else None,
  bspline_messages=n.get('counts',{}).get('bsplines'),original_database_unchanged=main_map==m.get('database_sha256'),localization_database_unchanged=main_map==local_map,
  final_control_state=n.get('last',{}).get('control_state'),final_planner_state=n.get('last',{}).get('planner_state'),
  final_physical_forward_speed_mps=float(truth['vx'][-1]),final_physical_yaw_rate_radps=float(truth['wz'][-1]),
  truth_subscribers=n.get('truth_subscribers'),goal_source='estimated mapping TF; physical correspondence evaluated offline at recorded timestamp',
  stop_policy=('native controller GOAL_REACHED, zero commands and estimated map XY distance < 0.25 m' if n.get('stop_policy')=='native' else 'test supervisor stops planar simulation at estimated map XY distance < 0.18 m; native controller final-stop behavior not evaluated'),
  simulation_model=json.loads((a.navigation/'simulation/simulator_summary.json').read_text()).get('model','unknown'),ground_truth_used_by_control=bool(n.get('truth_subscribers')),
  world_manifest=json.loads((a.mapping/'world_manifest.json').read_text()))
 if 'pitch'in truth.dtype.names:
  stats['maximum_abs_pitch_deg']=float(np.rad2deg(np.max(np.abs(truth['pitch']))))
  stats['maximum_abs_roll_deg']=float(np.rad2deg(np.max(np.abs(truth['roll']))))
  stats['maximum_hip_actuator_force_Nm']=float(np.max(truth['hip_peak']))
  stats['maximum_actual_forward_speed_mps']=float(np.max(truth['vx']))
  stats['maximum_commanded_forward_speed_mps']=float(np.max(truth['cmd_vx']))
  stats['minimum_commanded_leg_height_m']=float(np.min(truth['cmd_h']))
 stats['passed']=bool(n.get('completed') and final_error<=tolerance and contacts==0 and stats['height_contact_samples']==0 and stats['minimum_physical_leg_height_m']>=.14-1e-6 and stats['original_database_unchanged'] and stats['localization_database_unchanged'] and not stats['truth_subscribers'] and stats['localization_matches'] and np.ptp(truth['leg_height'])>.02)
 if n.get('stop_policy')=='native':stats['passed']=bool(stats['passed'] and stats['final_control_state']=='GOAL_REACHED' and abs(n.get('last',{}).get('cmd_vx',1))<.01 and abs(n.get('last',{}).get('cmd_wz',1))<.01 and abs(stats['final_physical_forward_speed_mps'])<.03 and abs(stats['final_physical_yaw_rate_radps'])<.05)
 (out/'evaluation.json').write_text(json.dumps(stats,ensure_ascii=False,indent=2)+'\n');print(json.dumps(stats,ensure_ascii=False,indent=2))
 # Register installed fonts explicitly; Matplotlib's cache may predate font installation.
 for file in font_manager.findSystemFonts():
  try:font_manager.fontManager.addfont(file)
  except (OSError,RuntimeError):pass
 fonts={f.name for f in font_manager.fontManager.ttflist}
 serif=next((f for f in ['Times New Roman','Tinos','Liberation Serif','DejaVu Serif'] if f in fonts),'DejaVu Serif')
 cn=next((f for f in ['SimSun','Noto Serif CJK SC','AR PL SungtiL GB','Noto Sans CJK SC','Droid Sans Fallback'] if f in fonts),None)
 if cn is None:raise RuntimeError('请安装宋体或 fonts-noto-cjk 后重新绘图，避免中文缺字。')
 plt.rcParams.update({'font.family':[serif,cn,'DejaVu Serif'],'font.size':9,'axes.labelsize':9.5,'xtick.labelsize':8.5,'ytick.labelsize':8.5,'legend.fontsize':8,'pdf.fonttype':42,'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False,'axes.edgecolor':'#374151','figure.facecolor':'white'})
 fig,axs=plt.subplots(3,1,figsize=(7.2,6.0),sharex=True,constrained_layout=True)
 for ax in axs:ax.set_axisbelow(True);ax.grid(color='#E5E7EB',ls='--',lw=.6)
 axs[0].plot(t,vx,color=BLUE,lw=1.8,label='前进速度指令');axs[0].set_ylabel('速度 / (m/s)');axs[0].legend(loc='upper right')
 axs[1].plot(t,h_true,color=GRAY,ls='--',lw=1.3,label='机身离地高度（独立评价）');axs[1].plot(t,measured_h,color=BLUE,lw=1.8,label='视觉离地高度');axs[1].plot(t,h_cmd+.0322,color=ORANGE,lw=1.2,label='腿高指令换算的机身高度');axs[1].set_ylabel('离地高度 / m');axs[1].legend(loc='best',ncol=1)
 axs[2].plot(t,physical_distance,color=GRAY,ls='--',lw=1.3,label='独立评价目标距离');axs[2].plot(t,estimated_distance,color=BLUE,lw=1.8,label='地图系估计目标距离');axs[2].set_ylabel('目标距离 / m');axs[2].set_xlabel('仿真时间 / s');axs[2].legend(loc='upper right')
 for extension in ['png','pdf']:fig.savefig(out/f'temporal.{extension}',dpi=300,bbox_inches='tight')
 plt.close(fig)
 snapshots=np.load(a.mapping/'measured_map_snapshots.npz');cloud=snapshots['cloud_map'];g=m['last'].get('observed_ground_z',0);cloud=cloud[(cloud[:,2]>g+.05)&(cloud[:,2]<g+1.)]
 low_index=int(np.nanargmin(np.where(np.isfinite(h_cmd),h_cmd,100))) if np.any(np.isfinite(h_cmd)) else len(t)//2
 # Select an actual mid-passage low-height frame, not the first isolated dip.
 low=np.flatnonzero(np.isfinite(h_cmd)&(h_cmd<.205))
 if len(low):low_index=int(low[len(low)//2])
 first=int(np.searchsorted(t,(n.get('goal_sent') or 1)-1));last=len(t)-1;indices=[min(first,last),low_index,last]
 (out/'keyframes.json').write_text(json.dumps({'times_s':[float(t[i]) for i in indices]},indent=2))
 files=sorted((a.navigation/'simulation/frames').glob('*.jpg'));ft=np.array([float(f.stem) for f in files])
 def camera(ax,time_value):
  index=int(np.argmin(abs(ft-time_value)));ax.imshow(Image.open(files[index]));ax.set_axis_off()
 def bev(ax,index):
  ax.scatter(cloud[::2,0],cloud[::2,1],s=.35,c='#CBD5E1',rasterized=True)
  ax.plot(path[:index+1,0],path[:index+1,1],c=BLUE,lw=1.7);p=path[index];angle=yaw(rows[index]['map_pose'][3:]);ax.scatter(*goal['pose'][:2],marker='*',s=65,c=ORANGE,zorder=5)
  ax.scatter(*p,s=40,c=BLUE,zorder=6);ax.arrow(p[0],p[1],.25*np.cos(angle),.25*np.sin(angle),width=.015,color=BLUE,zorder=7,length_includes_head=True)
  ax.set_aspect('equal');ax.set_xlim(cloud[:,0].min()-.1,cloud[:,0].max()+.1);ax.set_ylim(cloud[:,1].min()-.1,cloud[:,1].max()+.1);ax.set_xlabel('地图 X / m');ax.set_ylabel('地图 Y / m');ax.grid(color='#E5E7EB',ls='--',lw=.6)
 fig,axes=plt.subplots(2,3,figsize=(10.8,4.6),constrained_layout=True)
 labels=['导航启动','降身通过低横梁','到达目标']
 if not stats['passed']:labels[-1]='运行结束（未通过全部判据）'
 for col,i in enumerate(indices):
  camera(axes[0,col],t[i]);bev(axes[1,col],i);axes[0,col].set_title(f't = {t[i]:.1f} s',fontsize=9.5)
  axes[1,col].set_xlabel(f'地图 X / m\n\n({chr(97+col)}) {labels[col]}')
 for extension in ['png','pdf']:fig.savefig(out/f'process.{extension}',dpi=300,bbox_inches='tight')
 plt.close(fig)
 sensor_path=out/'original_sensor_frames.npz'
 if sensor_path.exists():
  sensor=np.load(sensor_path);stamps=json.loads(sensor_path.with_suffix('.json').read_text())
  fig,axes=plt.subplots(3,3,figsize=(9,5.7),constrained_layout=True)
  for col in range(3):
   for row,name in enumerate(['left_ir','right_ir','depth']):
    values=sensor[f'{name}_{col}'];ax=axes[row,col]
    ax.imshow(np.ma.masked_equal(values.astype(float)/1000.,0),cmap='viridis',vmin=0,vmax=6) if name=='depth' else ax.imshow(values,cmap='gray',vmin=0,vmax=255)
    ax.set_xticks([]);ax.set_yticks([])
    if col==0:ax.set_ylabel(['左 IR','右 IR','深度 / m'][row])
    if row==0:ax.set_title(f"t = {stamps['source_stamps'][f'{name}_{col}']:.2f} s")
  from matplotlib.cm import ScalarMappable
  fig.colorbar(ScalarMappable(norm=plt.Normalize(0,6),cmap='viridis'),ax=list(axes[2]),label='光轴深度 / m',shrink=.7)
  for extension in ['png','pdf']:fig.savefig(out/f'sensors.{extension}',dpi=300,bbox_inches='tight')
  plt.close(fig)
 if a.gif:
  fig,axes=plt.subplots(1,2,figsize=(9,3.4),constrained_layout=True);frames=[]
  selected=np.linspace(0,len(t)-1,min(100,len(t))).astype(int)
  for i in selected:
   for ax in axes:ax.clear()
   camera(axes[0],t[i]);bev(axes[1],i);fig.suptitle(f'传感器闭环导航    t = {t[i]:.1f} s    腿高 = {leg_true[i]:.3f} m',fontsize=10)
   fig.canvas.draw();frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[:,:,:3].copy()).convert('P',palette=Image.Palette.ADAPTIVE))
  frames[0].save(out/'sensor_navigation.gif',save_all=True,append_images=frames[1:],duration=120,loop=0);plt.close(fig)
if __name__=='__main__':main()
