#!/usr/bin/env python3
"""Recorded RGB-D -> estimated-pose point cloud -> body envelope and height-command replay.

This is an OFFLINE explanation. Orange points are normal/height selected surface
candidates, not a new online detector. No truth.csv / scene geometry is loaded.
"""
import argparse,json
from pathlib import Path
import cv2,numpy as np
from scipy.spatial.transform import Rotation,Slerp
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Rectangle
from PIL import Image
BLUE='#0F4C81';ORANGE='#EA580C';GRAY='#CBD5E1'
def style():
 for path in font_manager.findSystemFonts():
  try:font_manager.fontManager.addfont(path)
  except (OSError,RuntimeError):pass
 names={f.name for f in font_manager.fontManager.ttflist}
 cn=next((x for x in ['SimSun','Noto Serif CJK SC','AR PL SungtiL GB','Noto Sans CJK SC'] if x in names),'DejaVu Serif')
 plt.rcParams.update({'font.family':['DejaVu Serif',cn],'font.size':9,'axes.labelsize':9,'xtick.labelsize':8,'ytick.labelsize':8,'legend.fontsize':8,'axes.spines.top':False,'axes.spines.right':False,'pdf.fonttype':42,'axes.unicode_minus':False})
def main():
 ap=argparse.ArgumentParser();ap.add_argument('run',type=Path);ap.add_argument('--mapping',type=Path,required=True);a=ap.parse_args();out=a.run/'report';style()
 frames=np.load(out/'perception_replay_frames.npz');times=frames['times'];K=frames['K']
 rows=[r for r in json.loads((a.run/'observations.json').read_text()) if 'map_pose' in r];rt=np.array([r['t']-1 for r in rows]);poses=np.array([r['world_pose'] for r in rows]);maps=np.array([r['map_pose'] for r in rows]);rot=Slerp(rt,Rotation.from_quat(poses[:,3:]));maprot=Slerp(rt,Rotation.from_quat(maps[:,3:]))
 leg=np.array([r.get('/robot/leg_height',np.nan) for r in rows]);cmd=np.array([r.get('leg_height_cmd',np.nan) for r in rows]);visual=np.array([r.get('/realsense/height_above_ground',np.nan) for r in rows]);cloud=np.load(a.mapping/'measured_map_snapshots.npz')['cloud_obstacles'][::2]
 calibration=cv2.FileStorage(str(a.run/'config/vins.yaml'),cv2.FILE_STORAGE_READ);T=calibration.getNode('body_T_cam0').mat();calibration.release()
 fig,axes=plt.subplots(2,2,figsize=(11.4,7.1),constrained_layout=True);movie=[];stats=[]
 plt.colorbar(plt.cm.ScalarMappable(norm=plt.Normalize(0,6),cmap='viridis'),ax=axes[0,1],label='光轴深度 / m',fraction=.035,pad=.02)
 selected=[int(np.argmin(abs(times-t))) for t in [10.,16.,23.,25.,31.]]
 def draw(i):
  t=float(np.clip(times[i],rt[0],rt[-1]));R=rot([t]).as_matrix()[0];Rm=maprot([t]).as_matrix()[0];p=np.array([np.interp(t,rt,poses[:,k]) for k in range(3)]);pm=np.array([np.interp(t,rt,maps[:,k]) for k in range(3)])
  h=float(np.interp(t,rt,visual));ground=p[2]-h
  depth=frames['depth'][i].astype(float)/1000.;rgb=frames['color'][i]
  v,u=np.mgrid[0:depth.shape[0]:3,0:depth.shape[1]:3];d=depth[::3,::3]
  opt=np.stack([(u-K[0,2])*d/K[0,0],(v-K[1,2])*d/K[1,1],d],axis=-1)
  xyz=opt@(R@T[:3,:3]).T+p+R@T[:3,3]
  normal=np.cross(np.roll(xyz,-1,axis=1)-xyz,np.roll(xyz,-1,axis=0)-xyz)
  horizontal=np.abs(normal[:,:,2])/np.maximum(np.linalg.norm(normal,axis=-1),1e-12)>.90
  forward=R[:2,0]/np.linalg.norm(R[:2,0]);lateral=np.array([-forward[1],forward[0]])
  dx=(xyz[:,:,:2]-p[:2])@forward;dy=(xyz[:,:,:2]-p[:2])@lateral;z=xyz[:,:,2]-ground
  valid=(d>.1)&(d<6)&(abs(dy)<.65)&(z>-.05)&(z<1.3)
  roof=valid&horizontal&(z>.35)&(z<1.15)&(dx>.1);roof[-1,:]=False;roof[:,-1]=False
  overlay=np.zeros((*depth.shape,4));mask=np.repeat(np.repeat(roof,3,axis=0),3,axis=1)[:depth.shape[0],:depth.shape[1]];overlay[mask]=[.92,.35,.05,.55]
  for ax in axes.flat:ax.clear()
  axes[0,0].imshow(rgb);axes[0,0].imshow(overlay);axes[0,0].set_axis_off();axes[0,0].set_title('(a) 录包 RGB 与水平表面候选标注')
  axes[0,1].imshow(np.ma.masked_less_equal(depth,0),cmap='viridis',vmin=0,vmax=6);axes[0,1].set_axis_off();axes[0,1].set_title('(b) 录包深度图')
  ax=axes[1,0]
  # Actual mapping points -> world using recorded estimated map/world transforms.
  prior=(cloud-pm)@Rm@R.T+p;prior_dx=(prior[:,:2]-p[:2])@forward;prior_dy=(prior[:,:2]-p[:2])@lateral;prior_z=prior[:,2]-ground
  q=(abs(prior_dy)<.55)&(prior_z>.05)&(prior_z<1.2)&(prior_dx>-.8)&(prior_dx<3.4)
  ax.scatter(prior_dx[q],prior_z[q],s=1,c='#E5E7EB',label='RTAB-Map 底图',rasterized=True)
  ax.scatter(dx[valid],z[valid],s=2,c='#94A3B8',alpha=.7,label='当前深度点云',rasterized=True)
  if roof.sum():
   ax.scatter(dx[roof],z[roof],s=4,c=ORANGE,label='水平表面候选',rasterized=True)
   ax.annotate(f'候选表面约 {np.median(z[roof]):.2f} m',xy=(np.median(dx[roof]),np.median(z[roof])),xytext=(.7,.83),textcoords='axes fraction',arrowprops=dict(arrowstyle='->',color=ORANGE,lw=.8),color=ORANGE,fontsize=8)
  ax.add_patch(Rectangle((-.43,h),.86,.34,facecolor=BLUE,alpha=.13,edgecolor=BLUE,lw=1.4));ax.text(0,h+.15,'机身包络',ha='center',color=BLUE,fontsize=8)
  camera_offset=R@T[:3,3];cam=np.array([camera_offset[:2]@forward,h+camera_offset[2]]);ax.annotate('',xy=(cam[0]+.32,cam[1]),xytext=cam,arrowprops=dict(arrowstyle='-|>',color=BLUE,lw=1.3));ax.scatter(*cam,s=15,c=BLUE,marker='D')
  ax.axhline(0,c='#6B7280',lw=.8);ax.set(xlim=(-.8,3.4),ylim=(-.05,1.2),xlabel='相对前向距离 / m',ylabel='估计地面以上高度 / m',title='(c) 深度反投影、建图点云与规划包络');ax.set_aspect('equal',adjustable='box');ax.grid(c='#E5E7EB',ls='--',lw=.6);ax.legend(loc='upper right',fontsize=7)
  ax=axes[1,1];past=rt<=t;ax.plot(rt[past],leg[past],c=BLUE,lw=1.8,label='编码器 FK 腿高');ax.plot(rt[past],cmd[past],c=ORANGE,ls='--',lw=1.2,label='导航腿高指令');ax.axvline(t,c='#6B7280',ls=':',lw=.8);ax.set(xlim=(times[0],times[-1]),ylim=(.14,.36),xlabel='时间 / s',ylabel='腿高 / m',title='(d) 降身指令与关节反馈');ax.grid(c='#E5E7EB',ls='--',lw=.6);ax.legend(loc='upper right')
  row=rows[int(np.argmin(abs(rt-t)))];fig.suptitle(f"感知与降身联动回放    t = {t:.2f} s    {row.get('control_state','')}    腿高 = {np.interp(t,rt,leg):.3f} m",fontsize=11)
  stats.append({'t':t,'candidate_points':int(roof.sum()),'candidate_median_height_m':float(np.median(z[roof])) if roof.sum() else None})
  if i in selected:
   for ext in ['png','pdf']:fig.savefig(out/f'perception_height_{t:05.2f}.{ext}',dpi=300,bbox_inches='tight')
  fig.canvas.draw();movie.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[:,:,:3].copy()).convert('P',palette=Image.Palette.ADAPTIVE))
 for i in range(len(times)):draw(i)
 movie[0].save(out/'perception_height.gif',save_all=True,append_images=movie[1:],duration=150,loop=0);plt.close(fig)
 notes={'input':'Original recorded RGB/depth/CameraInfo plus recorded estimated VINS/map poses; no ground-truth pose or scene loaded','orange_points':'Offline explanatory surface selection: local depth normals within ~26 deg of gravity and estimated height 0.35–1.15 m; not an online beam detector or controller output','side_view':'Local heading horizontal projection. Ground reference from recorded visual height. Body rectangle is configured planning envelope, not CAD ground truth. Prior is actual RTAB-Map cloud.','timestamps':'VINS/map recorded poses interpolated with linear translation and Slerp; latest-TF evidence snapshots limit timing precision; visualization is offline, not an online synchronization audit','statistics':stats}
 (out/'perception_height_notes.json').write_text(json.dumps(notes,ensure_ascii=False,indent=2))
 print(out/'perception_height.gif')
if __name__=='__main__':main()
