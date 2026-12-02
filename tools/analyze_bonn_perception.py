#!/usr/bin/env python3
"""Operational coverage against YOLO/depth visibility, NOT annotated MOT accuracy."""
import argparse,csv,json,subprocess,tempfile
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Polygon,Rectangle
from PIL import Image
OLD='#C84B31';NEW='#0F4C81';ORANGE='#F59E0B'
def rotation(q):
 x,y,z,w=np.asarray(q)/np.linalg.norm(q)
 return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def project_box(track,record,K):
 c=np.array(track['center']);h=np.array(track['size'])/2;corners=np.array([c+h*[a,b,d] for a in (-1,1) for b in (-1,1) for d in (-1,1)])
 camera=(corners-np.array(record['camera_position']))@rotation(record['camera_quaternion']);camera=camera[camera[:,2]>.1]
 if not len(camera):return None
 uv=np.column_stack([K[0,0]*camera[:,0]/camera[:,2]+K[0,2],K[1,1]*camera[:,1]/camera[:,2]+K[1,2]])
 lo=np.maximum(uv.min(axis=0),[0,0]);hi=np.minimum(uv.max(axis=0),[640,480]);return [*lo,*hi] if np.all(hi>lo) else None
def iou(a,b):
 lo=np.maximum(a[:2],b[:2]);hi=np.minimum(a[2:],b[2:]);inter=np.maximum(hi-lo,0).prod();return float(inter/(max(1e-9,(a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-inter)))
def match(r,K):
 b=r.get('reference_bbox')
 if not b:return None,None,0.
 ref=np.array([b['cx']-b['w']/2,b['cy']-b['h']/2,b['cx']+b['w']/2,b['cy']+b['h']/2]);best=None
 for tr in r['tracks']:
  box=project_box(tr,r,K)
  if box is None:continue
  overlap=iou(np.array(box),ref)
  if overlap<.05:continue
  score=overlap+(.15 if tr['semantic']==1 else 0.)
  if best is None or score>best[0]:best=(score,tr,box,overlap)
 return (best[1],best[2],best[3]) if best else (None,None,0.)
def max_run(mask,times):
 best=total=0.
 for k,v in enumerate(mask):
  dt=times[k+1]-times[k] if k+1<len(times) else .1
  if v:total+=dt;best=max(best,total)
  else:total=0.
 return float(best)
def configure():
 from fontTools.ttLib import TTCollection
 path=subprocess.check_output(['fc-match','Noto Serif CJK SC','-f','%{file}'],text=True).strip()
 if path.endswith('.ttc'):
  col=TTCollection(path);font=next(f for f in col.fonts if any(n.nameID in (1,16) and 'CJK SC' in n.toUnicode() for n in f['name'].names));dest=Path(tempfile.gettempdir())/'bonn_noto_sc.ttf';font.save(dest);path=str(dest)
 font_manager.fontManager.addfont(path);zh=font_manager.FontProperties(fname=path).get_name();plt.rcParams.update({'font.family':['DejaVu Serif',zh],'pdf.fonttype':42,'axes.unicode_minus':False,'font.size':9,'axes.labelsize':9.5,'xtick.labelsize':8.5,'ytick.labelsize':8.5,'legend.fontsize':8,'figure.facecolor':'white'})
def style(ax):
 ax.spines[['top','right']].set_visible(False);ax.grid(color='#E5E7EB',ls='--',lw=.6);ax.set_axisbelow(True)
def save(fig,path):
 for ext in ('png','pdf'):fig.savefig(path.with_suffix('.'+ext),dpi=300,bbox_inches='tight')
 plt.close(fig)
def evaluate_frs(binary,records):
 lines=[]
 for i,r in enumerate(records):
  lines.append(f"{i} {r['time']:.9f} {r['frs_epoch']} 1 {len(r['frs'])}")
  for o in r['frs']:lines.append(' '.join(map(str,[o['id'],o['state'],int(o['observed']),o['last_observed'],*o['position'][:2],*o['velocity'],o['radius'],*o['covariance']])))
 out=subprocess.run([str(binary)],input='\n'.join(lines)+'\n',capture_output=True,text=True,check=True).stdout;return list(csv.DictReader(out.splitlines()))
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,default=Path(__file__).resolve().parent/'results');ap.add_argument('--evaluator',type=Path);ap.add_argument('--ours-label',default='语义宽限');a=ap.parse_args();root=a.root
 if a.evaluator is None:a.evaluator=root/'evaluate_snapshot_frs' if (root/'evaluate_snapshot_frs').exists() else Path(__file__).resolve().parents[1]/'frs_bag_compare_20261202/evaluate_snapshot_frs'
 configure();summary=[];data={};predictions={}
 sequences=sorted(p for p in root.glob('rgbd_bonn_person*') if p.is_dir())
 fig,axes=plt.subplots(3,len(sequences),figsize=(8.3,7.2),sharex='col',squeeze=False,constrained_layout=True)
 for col,folder in enumerate(sequences):
  manifest=json.loads((folder/'manifest.json').read_text());K=np.array(manifest['intrinsics']);data[folder.name]={};previous_inputs=None
  for method,color,ls,lw in [('baseline',OLD,':',1.4),('ours',NEW,'-',1.8)]:
   records=json.loads((folder/method/'records.json').read_text());inputs=[r['yolo'] for r in records]
   if previous_inputs is not None:assert inputs==previous_inputs,'semantic inputs differ across methods'
   previous_inputs=inputs;rows=[];switches=0;prior_id=None;prior_index=-2
   for r in records:
    tr,box,overlap=match(r,K);eligible=r.get('reference_eligible',False);frs=next((o for o in r['frs'] if tr and o['id']=='onboard_'+str(tr['id'])),None)
    row=dict(index=r['index'],time=r['relative_time'],eligible=eligible,matched=bool(tr),id=tr['id'] if tr else -1,dynamic=bool(tr and tr['dynamic']),grace=bool(tr and tr['grace']),coast=bool(tr and tr['coast']),frs=bool(frs),kf_speed=float(np.linalg.norm(tr['velocity'])) if tr else None,frs_speed=float(np.linalg.norm(frs['velocity'])) if frs else None,iou=overlap,valid_cluster=bool(tr and max(tr['size'])<3.),oversized_cluster=bool(tr and max(tr['size'])>=3.),semantic_support=tr['semantic'] if tr else -1)
    if eligible and tr:
     if prior_index==r['index']-1 and prior_id!=tr['id']:switches+=1
     prior_id=tr['id'];prior_index=r['index']
    r['matched_target']=tr;r['matched_projection']=box;rows.append(row)
   n=sum(r['eligible'] for r in rows);times=np.array([r['time'] for r in rows]);eligible=np.array([r['eligible'] for r in rows]);matched=np.array([r['matched'] for r in rows]);valid_cluster=np.array([r['valid_cluster'] for r in rows]);dyn=np.array([r['dynamic'] for r in rows]);frs_valid=np.array([r['frs'] for r in rows]);ids=sorted({r['id'] for r in rows if r['eligible'] and r['matched']})
   item=dict(sequence=folder.name,method=method,total_frames=len(rows),eligible_yolo_depth_frames=n,roi_overlapping_cloud_frames=int(np.sum(eligible&matched)),roi_overlapping_cloud_pct=float(100*np.sum(eligible&matched)/max(1,n)),size_qualified_candidate_frames=int(np.sum(eligible&valid_cluster)),size_qualified_candidate_pct=float(100*np.sum(eligible&valid_cluster)/max(1,n)),oversized_cluster_frames=int(np.sum(eligible&matched&~valid_cluster)),dynamic_output_frames=int(np.sum(eligible&dyn)),dynamic_output_pct=float(100*np.sum(eligible&dyn)/max(1,n)),frs_available_frames=int(np.sum(eligible&frs_valid)),frs_available_pct=float(100*np.sum(eligible&frs_valid)/max(1,n)),overlapping_candidate_ids_count=len(ids),adjacent_candidate_id_changes=switches,longest_no_roi_overlapping_cloud_s=max_run(eligible&~matched,times),longest_reference_eligible_frs_absence_s=max_run(eligible&~frs_valid,times),grace_frames=int(sum(r['eligible'] and r['grace'] for r in rows)),ground_supported_frames=sum(r['ground_status']=='ready' for r in records),no_local_ground_support_frames=sum(r['ground_status']=='no_local_ground_support' for r in records),candidate_ids=ids)
   item['detector_ack_wall_ms_median']=float(np.median([r['detector_ack_wall_ms'] for r in records]))
   item['metric_scope']='YOLO+depth operational reference; no person GT/MOTA/precision/recall'
   summary.append(item);data[folder.name][method]=(records,rows)
   with (folder/method/'frame_metrics.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
   q=evaluate_frs(a.evaluator,records);predictions[(folder.name,method)]=q
   target_by_index={r['index']:('onboard_'+str(r['id'])) for r in rows if r['eligible'] and r['matched']}
   areas=[4*float(r['hx'])*float(r['hy']) for r in q if r['accepted']=='1' and float(r['horizon'])==1.5 and target_by_index.get(int(r['index']))==r['id']]
   item['position_frs_1_5s_area_median_m2']=float(np.median(areas)) if areas else None;item['position_frs_1_5s_area_max_m2']=max(areas) if areas else None
   with (folder/method/'production_frs.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=q[0].keys());w.writeheader();w.writerows(q)
   speeds=np.array([r['frs_speed'] if r['eligible'] and r['frs_speed'] is not None else np.nan for r in rows]);state=np.where(valid_cluster,np.where(dyn&frs_valid,2,1),0).astype(float);state[~eligible]=np.nan;id_values=np.array([r['id'] if r['eligible'] and r['matched'] else np.nan for r in rows])
   axes[0,col].plot(times,speeds,color=color,ls=ls,lw=lw,label='基线' if method=='baseline' else a.ours_label)
   axes[1,col].plot(times,state,color=color,ls=ls,lw=lw,marker='o' if method=='baseline' else '^',markevery=15,ms=3,mfc='white' if method=='baseline' else color)
   axes[2,col].plot(times,id_values,color=color,ls=ls,lw=lw)
  axes[0,col].set_title('Person tracking'+(' 2' if folder.name.endswith('2') else ' 1'),loc='left',fontsize=10.5);axes[0,col].legend(frameon=False,ncol=2)
  axes[0,col].set_ylabel('目标 FRS 速度 / (m/s)');axes[1,col].set_ylabel('目标输出状态');axes[1,col].set_yticks([0,1,2],['无有效候选','尺寸合格候选','动态/FRS']);axes[1,col].set_ylim(-.2,2.3);axes[2,col].set_ylabel('选中候选 ID');axes[2,col].set_xlabel('数据时间 / s')
  for ax in axes[:,col]:style(ax)
 save(fig,root/'bonn_temporal_comparison');(root/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2))
 with (root/'summary.csv').open('w') as f:
  w=csv.DictWriter(f,fieldnames=summary[0].keys());w.writeheader();w.writerows(summary)
 # Current-method keyframes: evenly spaced, including failures; no cherry picking.
 for folder in sequences:
  manifest=json.loads((folder/'manifest.json').read_text());K=np.array(manifest['intrinsics']);records,_=data[folder.name]['ours'];available=[r for r in records if (folder/'ours/frames'/f'{r["index"]:04d}.jpg').exists()]
  visible=[r for r in available if r.get('reference_eligible')] or available
  selected=[visible[int(j)] for j in np.linspace(0,len(visible)-1,4)]
  fig,axs=plt.subplots(2,4,figsize=(11.2,5.5),constrained_layout=True)
  for col,r in enumerate(selected):
   draw_rgb(axs[0,col],folder,r);draw_bev(axs[1,col],folder,r,predictions[(folder.name,'ours')]);axs[0,col].set_title(f't = {r["relative_time"]:.2f} s',fontsize=10)
  save(fig,root/(folder.name+'_keyframes'))
  # GIF RGB + actual point cloud/FRS. Sample every 3 original test frames.
  from matplotlib.animation import FuncAnimation,PillowWriter
  fig,axs=plt.subplots(1,2,figsize=(8.4,4),constrained_layout=True)
  def update(i):
   r=available[i]
   for ax in axs:ax.clear()
   draw_rgb(axs[0],folder,r);draw_bev(axs[1],folder,r,predictions[(folder.name,'ours')]);axs[0].set_title(f't = {r["relative_time"]:.2f} s',fontsize=10);axs[1].set_title('相机局部点云与位置 FRS',fontsize=10)
   return []
  animation=FuncAnimation(fig,update,frames=len(available),interval=200,blit=False);animation.save(root/(folder.name+'_replay.gif'),writer=PillowWriter(fps=5),dpi=100);plt.close(fig)
 print(json.dumps(summary,ensure_ascii=False,indent=2))
def draw_rgb(ax,folder,r):
 ax.imshow(Image.open(folder/'ours/frames'/f'{r["index"]:04d}.jpg'));b=r.get('reference_bbox')
 if b:ax.add_patch(Rectangle((b['cx']-b['w']/2,b['cy']-b['h']/2),b['w'],b['h'],fill=False,edgecolor='#9CA3AF',lw=1.1,ls='--'))
 tr=r.get('matched_target');box=r.get('matched_projection')
 if tr and box:
  ax.add_patch(Rectangle(box[:2],box[2]-box[0],box[3]-box[1],fill=False,edgecolor=NEW,lw=1.6));ax.text(8,22,f'ID {tr["id"]} | '+('merged cloud' if max(tr['size'])>=3. else ('dynamic' if tr['dynamic'] else 'tracked')),color='white',fontsize=8,bbox=dict(facecolor=NEW,alpha=.8,edgecolor='none',pad=2))
 else:ax.text(8,22,'No person candidate' if not b else 'No matched 3D target',color='white',fontsize=8,bbox=dict(facecolor='#6B7280',alpha=.8,edgecolor='none',pad=2))
 ax.set_xlim(0,640);ax.set_ylim(480,0);ax.axis('off')
def draw_bev(ax,folder,r,predictions):
 R=rotation(r['camera_quaternion']);p=np.array(r['camera_position']);forward=R[:2,2];forward/=np.linalg.norm(forward);B=np.array([forward,[-forward[1],forward[0]]]);local=lambda x:(np.asarray(x)[...,:2]-p[:2])@B.T
 path=folder/'ours/frames'/f'{r["index"]:04d}_cloud.npz'
 if path.exists():
  cloud=np.load(path);bg=cloud['filtered'];dyn=cloud['dynamic'];bg=bg[::max(1,len(bg)//2000)]
  if len(bg):v=local(bg);ax.scatter(v[:,0],v[:,1],s=1,c='#D1D5DB',alpha=.5,rasterized=True)
  if len(dyn):v=local(dyn);ax.scatter(v[:,0],v[:,1],s=3,c=NEW,alpha=.65,rasterized=True)
 if path.exists() and 'foreground' in cloud and len(cloud['foreground']):
  v=local(cloud['foreground']);ax.scatter(v[:,0],v[:,1],s=2,c='#0D9488',alpha=.5,rasterized=True)
 tr=r.get('matched_target')
 if tr:
  c=local(np.array([tr['center']]))[0];ax.plot(*c,marker='o',color=NEW,ms=4)
  for item in predictions:
   if int(item['index'])!=r['index'] or item['id']!='onboard_'+str(tr['id']) or float(item['horizon'])==0 or item['accepted']!='1':continue
   x,y,hx,hy=map(float,(item['cx'],item['cy'],item['hx'],item['hy']));poly=local([[x-hx,y-hy],[x+hx,y-hy],[x+hx,y+hy],[x-hx,y+hy]])
   if np.any(poly[:,0]<-.5) or np.any(poly[:,0]>4.5) or np.any(abs(poly[:,1])>2.5):ax.text(.02,.98,'FRS 部分超出显示范围',transform=ax.transAxes,va='top',fontsize=7,color='#92652B')
   ax.add_patch(Polygon(poly,closed=True,facecolor=ORANGE,edgecolor=ORANGE,alpha=.15,lw=1.))
 ax.plot(0,0,marker='D',color='#374151',ms=4);ax.annotate('',xy=(.45,0),xytext=(0,0),arrowprops=dict(arrowstyle='-|>',color='#374151'));ax.set_xlim(-.5,4.5);ax.set_ylim(-2.5,2.5);ax.set_aspect('equal');ax.set_xlabel('前向 / m');ax.set_ylabel('左向 / m');style(ax)
if __name__=='__main__':main()
