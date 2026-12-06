#!/usr/bin/env python3
"""Render real replay outputs; never synthesizes missing clouds/poses/tracks."""
import json,io,subprocess,bisect,re
from pathlib import Path
from collections import Counter
import numpy as np
import csv
from types import SimpleNamespace
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Polygon,Rectangle
from scipy.spatial.transform import Rotation
from PIL import Image
from common import OUT,MANIFEST,CONFIG
BASE=OUT
REF=Path(__file__).resolve().parents[2]/'assets'
for f in (REF/'fonts').glob('*.ttf'):font_manager.fontManager.addfont(str(f))
plt.rcParams.update({'font.family':['Times New Roman','Songti SC','DejaVu Serif'],'font.size':9,'axes.spines.top':False,'axes.spines.right':False,'axes.unicode_minus':False,'pdf.fonttype':42})
BLUE='#0F4C81';ORANGE='#EA580C';GRAY='#C6CCD3'
def load(p):return json.loads(p.read_text())
def ordered(d):return sorted((float(t),v) for t,v in d.items())
def past(seq,t,age=.35):
 i=bisect.bisect_right([v[0] for v in seq],t)-1
 return seq[i] if i>=0 and t-seq[i][0]<=age else (None,None)
def style(ax):ax.grid(color='#E5E7EB',ls='--',lw=.6);ax.set_axisbelow(True)
def run(scene,lo,hi):
 p=BASE/scene;o=p/'secondpass/ours';out=p/'report';out.mkdir(exist_ok=True)
 rgb=load(p/'firstpass/rgb.json');origin=rgb[0]['time'];rgbseq=[(r['time'],r)for r in rgb]
 sem=[(r['time'],r['boxes'])for r in load(p/'firstpass/semantics.json')]
 poses=load(p/'poses_base.json')['/odometry_imu_base'];pt=np.array([v['time']for v in poses])
 cfg=load(p/'firstpass/config/calibration.json') if (p/'firstpass/config/calibration.json').exists() else None
 cfg=yaml.safe_load((o/'detector.yaml').read_text())['/**']['ros__parameters']['onboard_detector']
 ext=np.array(cfg['body_to_camera']).reshape(4,4);extc=np.array(cfg['body_to_camera_color']).reshape(4,4)
 tracked=ordered(load(o/'tracked.json'));frs=ordered(load(o/'frs.json'));snap=ordered(load(o/'snapshots.json'));frames=[(v['time'],v)for v in load(o/'frames.json')]
 lines=[]
 for i,(t,v) in enumerate(frs):
  lines.append(' '.join(map(str,[i,t,v['epoch'],int(v['healthy']),len(v['obstacles']),t])))
  for b in v['obstacles']:lines.append(' '.join(map(str,[b['id'],b['state'],int(b['observed']),b['last_observed'],*b['position'][:2],*b['velocity'],b['radius'],*b['covariance']])))
 exe=REF/'evaluate_frs_query';res=subprocess.run([str(exe)],input='\n'.join(lines)+'\n',text=True,capture_output=True,check=True)
 (out/'frs_predictions.csv').write_text(res.stdout);groups={}
 for row in csv.DictReader(io.StringIO(res.stdout)):
  vals={k:(v if k=='id' else float(v))for k,v in row.items()};groups.setdefault(int(vals['index']),[]).append(SimpleNamespace(**vals))
 def transform(t):
  i=np.argmin(abs(pt-t))
  if abs(pt[i]-t)>.03:return None,None,None
  pose=poses[i];T=np.eye(4);T[:3,:3]=Rotation.from_quat(pose['quaternion']).as_matrix();T[:3,3]=pose['position'];C=T@ext;D=T@extc
  forward=C[:2,2];forward=forward/np.linalg.norm(forward);basis=np.column_stack((forward,[-forward[1],forward[0]]))
  return C,D,basis
 def draw(axs,t):
  for a in axs:a.clear()
  a,b,c=axs;_,r=past(rgbseq,t,.4)
  if r:a.imshow(Image.open(p/'firstpass'/r['path']))
  _,boxes=past(sem,t,.15)
  for box in boxes or []:
   a.add_patch(Rectangle((box['cx']-box['w']/2,box['cy']-box['h']/2),box['w'],box['h'],fill=False,ec='#0D9488',lw=1))
  _,s=past(snap,t,.3);processed=s['processed_stamp'] if s else t
  _,tr=past(tracked,processed+.0001,.1);tr=tr or []
  C,D,basis=transform(processed)
  _,frame=past(frames,processed,.35)
  if C is not None:
   def bev(x):return (np.asarray(x)[...,:2]-C[:2,3])@basis
   if frame:
    cloud=np.load(o/'frames'/f"{frame['index']:04d}.npz")
    for key,color,size,alpha in [('filtered',GRAY,1,.45),('dynamic',BLUE,4,.85)]:
     pts=cloud[key]
     if not len(pts):continue
     xy=bev(pts);b.scatter(-xy[:,1],pts[:,2]-C[2,3],s=size,c=color,alpha=alpha,rasterized=True);c.scatter(xy[:,0],xy[:,1],s=size,c=color,alpha=alpha,rasterized=True)
   fx,fy,cx,cy=cfg['color_intrinsics'];inv=np.linalg.inv(D)
   for obj in tr:
    if not obj['dynamic']:continue
    ctr=np.array(obj['center']);size=np.array(obj['size']);verts=np.array([ctr+size/2*np.array([x,y,z])for x in [-1,1]for y in [-1,1]for z in [-1,1]])
    uvw=(np.c_[verts,np.ones(8)]@inv.T)[:,:3]
    if np.all(uvw[:,2]>.1):
     uv=uvw[:,:2]/uvw[:,2,None]*[fx,fy]+[cx,cy]
     for j in range(8):
      for bit in [1,2,4]:
       k=j^bit
       if j<k:a.plot(uv[[j,k],0],uv[[j,k],1],c=BLUE,lw=1.1)
     a.text(*np.clip(uv.min(axis=0),[3,16],[570,460]),f"ID {obj['id']}"+(' Coast' if obj['coast'] else ''),color='white',fontsize=8,bbox=dict(fc=BLUE,alpha=.8,pad=1))
    xy=bev(ctr);c.scatter(*xy,c=BLUE,s=24)
   ft,packet=past(frs,t,.3)
   if packet:
    fi=bisect.bisect_left([x[0]for x in frs],ft);g=groups.get(fi,[])
    for row in g:
     if row.horizon==0 or row.accepted!=1:continue
     corners=np.array([[row.cx+dx*row.hx,row.cy+dy*row.hy]for dx,dy in [(-1,-1),(1,-1),(1,1),(-1,1)]])
     c.add_patch(Polygon(bev(corners),ec=ORANGE,fc=ORANGE,alpha=.12,lw=1.1))
   else:c.text(.5,.85,'暂无有效 FRS',transform=c.transAxes,ha='center',color='#6B7280')
  else:c.text(.5,.5,'VINS 初始化中',transform=c.transAxes,ha='center')
  a.set_xlim(0,640);a.set_ylim(480,0);a.axis('off')
  b.set(xlim=(-2.4,2.4),ylim=(-1.5,1.8),xlabel='右向距离 / m',ylabel='相对相机高度 / m');b.set_aspect('equal');style(b)
  c.set(xlim=(-.1,4.2),ylim=(-2.2,2.2),xlabel='前向距离 / m',ylabel='左向距离 / m');c.set_aspect('equal');style(c)
  c.annotate('',xy=(.55,0),xytext=(0,0),arrowprops=dict(arrowstyle='->',color='#374151',lw=1.4));c.text(.05,-.3,'相机前向',fontsize=8)
  for ax,title in zip(axs,['RGB 与检测框','真实动态点云','相机局部 BEV 与 FRS']):ax.set_title(title,fontsize=10)
  a.text(.02,.97,f'{scene}   t = {t-origin:.2f} s',transform=a.transAxes,va='top',color='white',bbox=dict(fc='black',alpha=.6,pad=2))
 times=np.arange(lo,hi,.2)+origin;imgs=[]
 fig,axs=plt.subplots(1,3,figsize=(12.8,4.1),layout='constrained')
 for t in times:
  draw(axs,t);fig.canvas.draw();imgs.append(Image.fromarray(np.array(fig.canvas.buffer_rgba())[:,:,:3]).convert('P',palette=getattr(Image, 'Palette', Image).ADAPTIVE))
 imgs[0].save(out/f'{scene}_rgb_cloud_frs.gif',save_all=True,append_images=imgs[1:],duration=200,loop=0,optimize=False);plt.close(fig)
 fig,axs=plt.subplots(3,3,figsize=(12.8,11),layout='constrained')
 for row,t in zip(axs,origin+np.linspace(lo+.5,hi-.5,3)):draw(row,t)
 for extn in ['png','pdf']:fig.savefig(out/f'{scene}_keyframes.{extn}',dpi=300,bbox_inches='tight')
 plt.close(fig)
 # Raw continuity states: no ground-truth target association is claimed.
 tgrid=np.arange(lo,hi,.04)+origin;counts=[];speeds=[];states=[]
 for t in tgrid:
  _,v=past(frs,t,.3);obs=v['obstacles'] if v and v['healthy'] else []
  counts.append(len(obs));speeds.append(max([np.linalg.norm(v['velocity'])for v in obs],default=np.nan));states.append(max([v['state'] for v in obs],default=0))
 fig,axs=plt.subplots(2,1,figsize=(7.2,4.3),sharex=True,layout='constrained')
 axs[0].plot(tgrid-origin,speeds,c=BLUE,lw=1.8);axs[0].set_ylabel('FRS 最大目标速度 / (m/s)')
 axs[1].step(tgrid-origin,counts,c=BLUE,where='post',lw=1.6);axs[1].set(ylabel='FRS 目标数',xlabel='时间 / s');axs[1].set_yticks(range(max(counts)+1))
 for a in axs:style(a)
 for extn in ['png','pdf']:fig.savefig(out/f'{scene}_temporal.{extn}',dpi=300,bbox_inches='tight')
 plt.close(fig)
 outcomes=Counter();reasons=Counter();errors=[]
 for e in load(o/'events.json').values():
  for s in e['statuses']:
   reasons[s['message']]+=1;outcomes[s['values'].get('outcome','unknown')]+=1
   try:errors.append(abs(float(s['values']['pose_minus_depth_s']))*1000)
   except (ValueError,KeyError):pass
 summary=dict(scene=scene,display_crop_seconds=[lo,hi],first_rgb_stamp=origin,ground=load(o/'ground.json'),sync_outcomes=dict(outcomes),sync_reasons=dict(reasons),sync_abs_error_ms_p95=float(np.nanpercentile(errors,95)),display_any_frs_fraction=float(np.mean(np.array(counts)>0)),max_simultaneous_frs=max(counts),max_frs_velocity=float(np.nanmax(speeds)),frs_unique_ids=sorted({x['id']for _,v in frs for x in v['obstacles']}),note='any-FRS coverage is not person recall; includes all targets. Speed is maximum over targets; no GT accuracy claim.')
 (out/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2));print(json.dumps(summary,ensure_ascii=False),flush=True)
if __name__=='__main__':
 for scene,meta in CONFIG['datasets'].items():run(scene,*meta['display_crop_s'])
