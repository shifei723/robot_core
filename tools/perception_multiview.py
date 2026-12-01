#!/usr/bin/env python3
"""Multiview scientific plots with explicit measured/replayed/schematic provenance.
Called by analyze_perception_exp.py. Only numpy/matplotlib/Pillow are needed.

Optional keyframe JSON schema:
{"keyframes":[{"scene":"S2","label":"t1","t_msg":...,"t_rel":...,
 "rgb_image_path":"frame.png","depth_image_path":"depth.png",
 "bbox_xyxy":[x1,y1,x2,y2],"detector_cloud_path":"cloud.npz"}]}

NPZ: points_world[N,3], selected[N] bool, core[N] bool,
background_world[M,3], center_world[3], height_bounds[2].
Points from a detector replay are NOT the original historical output.
If files are missing, schematic fallbacks are visibly labelled as such.
No unrecorded occlusion or Coast event is invented.
"""
import json
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle,Ellipse,Polygon
from matplotlib.lines import Line2D
from PIL import Image

INK='#374151';GRAY='#D1D5DB';ORANGE='#EA580C';AMBER='#F59E0B'


def source_path(entry,key,base):
    if not entry.get(key):return None
    p=Path(entry[key]);return p if p.is_absolute() else base/p


def read_cloud(entry,base):
    # Actual detector replay outputs take precedence over independent reconstruction.
    for key,source in [('detector_cloud_path','检测器隔离回放'),('cloud_path','深度离线重建')]:
        p=source_path(entry,key,base)
        if p and p.exists():
            with np.load(p) as a:cloud={k:a[k].copy() for k in a.files}
            cloud['source']=source;cloud['schematic']=False
            if key=='detector_cloud_path' and 'dynamic' not in entry.get('replay_outputs',{}):
                fallback=source_path(entry,'cloud_path',base)
                if fallback and fallback.exists():
                    with np.load(fallback) as a:cloud={k:a[k].copy() for k in a.files}
                    cloud.update(source='深度离线重建\n（未采到同刻检测云）',schematic=False,dynamic_output_not_captured=True)
                    return cloud
            if key=='detector_cloud_path' and len(cloud['points_world'])==0:
                # Empty dynamic output remains empty. Visualize the REAL filtered
                # points in the REAL tracked candidate box, explicitly non-dynamic.
                candidates=entry.get('replay_outputs',{}).get('tracked',{}).get('items',[])
                background=cloud.get('background_world',np.empty((0,3)))
                reference_path=source_path(entry,'cloud_path',base)
                reference=np.r_[entry['target_obs_xy'],0.] if 'target_obs_xy' in entry else None
                if reference is None and reference_path and reference_path.exists():
                    with np.load(reference_path) as ref:reference=ref.get('center_world',None)
                if reference is None:reference=np.array([0.,1.,0.])
                if candidates and len(background):
                    box=min(candidates,key=lambda b:np.linalg.norm(np.array(b['obs'])-reference[:2]))
                    keep=np.all((background>=np.array(box['lo'])-.01)&(background<=np.array(box['hi'])+.01),axis=1)
                    points=background[keep]
                    cloud.update(points_world=points,selected=np.ones(len(points),bool),core=np.zeros(len(points),bool),
                                 source='检测器回放：跟踪候选\n（当前未判动态）',dynamic_output_empty=True)
                    if len(points)>=6:
                        zs=np.sort(points[:,2]);low,high=zs[int(.35*(len(zs)-1))],zs[int(.85*(len(zs)-1))]
                        core=(points[:,2]>=low)&(points[:,2]<=high)
                        cloud.update(core=core,height_bounds=np.array([low,high]),center_world=np.median(points[core],axis=0))
            elif key=='detector_cloud_path':cloud['source']='检测器回放：动态点簇'
            return cloud
    # Safe depth-image interface when no recorded point cloud is supplied.
    p=source_path(entry,'depth_image_path',base)
    if p and p.exists():
        depth=np.asarray(Image.open(p)).astype(float)/entry.get('depth_scale',1000.)
        if depth.ndim==2:
            v,u=np.mgrid[0:depth.shape[0]:3,0:depth.shape[1]:3];z=depth[::3,::3]
            fx,fy,cx,cy=entry.get('depth_intrinsics',[311.70135498,311.70135498,320.5,198.])
            xyz=np.c_[z.ravel(),-(u.ravel()-cx)*z.ravel()/fx,-(v.ravel()-cy)*z.ravel()/fy]
            xyz=xyz[np.isfinite(xyz).all(axis=1)&(xyz[:,0]>.3)&(xyz[:,0]<4)]
            # No semantic/motion label is inferred merely from a depth image.
            return dict(points_world=xyz,selected=np.zeros(len(xyz),bool),core=np.zeros(len(xyz),bool),
                        local_frame=True,source='输入深度反投影（未提供候选标签）',schematic=False)
    # Explicit pedagogical diagram: not an experimental point cloud.
    rng=np.random.default_rng(35)
    torso=np.c_[rng.normal(1.,.055,500),rng.normal(0.,.12,500),rng.uniform(-.35,.5,500)]
    limbs=np.c_[rng.normal(1.,.045,160),rng.choice([-1,1],160)*rng.uniform(.17,.42,160),rng.uniform(-.4,.3,160)]
    points=np.vstack([torso,limbs]);low,high=np.quantile(points[:,2],[.35,.85])
    core=(points[:,2]>=low)&(points[:,2]<=high)
    return dict(points_world=points,selected=np.ones(len(points),bool),core=core,
                center_world=np.median(points[core],axis=0),height_bounds=np.array([low,high]),
                local_frame=True,source='点云处理原理示意（非实测）',schematic=True)


def camera_frame(entry):
    p=entry.get('base_pose',{});ext=entry.get('base_camera_extrinsic',{})
    camera_z=p.get('z',0.)+ext.get('translation',[0,0,0])[2]
    return camera_z


def rgba_panel(ax,entry,base,api):
    p=source_path(entry,'rgb_image_path',base)
    has_image=p is not None and p.exists()
    if has_image:
        image=np.asarray(Image.open(p).convert('RGB'));ax.imshow(image)
        h,w=image.shape[:2];box=entry.get('bbox_xyxy')
        provenance='实拍 RGB · 离线检测框'
    else:
        w,h=640,480;ax.set_xlim(0,w);ax.set_ylim(h,0);ax.set_aspect('equal')
        ax.add_patch(Ellipse((320,140),75,85,fc='#E5E7EB',ec='#9CA3AF'))
        ax.add_patch(Rectangle((255,188),130,190,fc='#E5E7EB',ec='#9CA3AF'))
        box=entry.get('bbox_xyxy',[215,80,430,440]);provenance='相机场景原理示意（非实拍）'
    if box:
        x1,y1,x2,y2=box;dx=.05*(x2-x1);dy=.05*(y2-y1)
        ax.add_patch(Rectangle((x1,y1),x2-x1,y2-y1,fill=False,ec=api.COLORS['Ours'],lw=1.9))
        ax.add_patch(Rectangle((x1+dx,y1+dy),x2-x1-2*dx,y2-y1-2*dy,fill=False,ec=api.COLORS['NoSem'],ls='--',lw=1.5))
        # Keep the actual image visible; no unmeasured masks are painted over it.
        text='5% 内缩核心框\n前景深度门控'
        gate=entry.get('foreground_depth_m')
        if gate is not None and np.isfinite(gate):text+='\n前景深度参考 %.2f m'%gate
        ax.text(.025,.025,text,transform=ax.transAxes,va='bottom',fontsize=8.5,color=INK,
                bbox=dict(fc='white',ec='#E5E7EB',alpha=.88,pad=3))
    elif has_image:
        ax.text(.025,.035,'未提供可靠检测框',transform=ax.transAxes,fontsize=8.5,
                bbox=dict(fc='white',ec='none',alpha=.85))
    ax.text(.025,.97,provenance,transform=ax.transAxes,va='top',fontsize=8.5,
            bbox=dict(fc='white',ec='none',alpha=.85,pad=2))
    ax.set_xlim(0,w);ax.set_ylim(h,0);ax.set_xticks([]);ax.set_yticks([])
    for spine in ax.spines.values():spine.set_visible(True);spine.set_color('#4B5563');spine.set_linewidth(.8)


def project_cloud(cloud,view,entry):
    points=np.asarray(cloud['points_world'])
    if cloud.get('local_frame',False):return points.copy()
    xy=view.points(points[:,:2]) if view.valid else points[:,:2]
    return np.c_[xy,points[:,2]-camera_frame(entry)]


def cloud_panel(ax,entry,cloud,case,api):
    api.axes_style(ax);view=case['view'];p=project_cloud(cloud,view,entry)
    chosen=np.asarray(cloud.get('selected',np.zeros(len(p),bool)),bool)
    core=np.asarray(cloud.get('core',np.zeros(len(p),bool)),bool)
    background=cloud.get('background_world',cloud['points_world'])
    bg=dict(cloud);bg['points_world']=background;b=project_cloud(bg,view,entry)
    if len(b):
        step=max(1,len(b)//2000);ax.scatter(b[::step,1],b[::step,2],s=3,c=GRAY,alpha=.45,lw=0,zorder=1)
    if chosen.any():
        edge=chosen&~core;ii=np.flatnonzero(edge);ii=ii[::max(1,len(ii)//1000)]
        ax.scatter(p[ii,1],p[ii,2],s=15 if chosen.sum()<500 else 5,c='#C84B31',alpha=.55,lw=0,zorder=2)
        ii=np.flatnonzero(core);ii=ii[::max(1,len(ii)//1400)]
        ax.scatter(p[ii,1],p[ii,2],s=18 if chosen.sum()<500 else 5,c=api.COLORS['Ours'],alpha=.75,lw=0,zorder=3)
        sample=p[chosen];low,high=np.quantile(sample[:,2],[.35,.85])
        # The code uses order-statistic quantiles; display the stored values when available.
        if 'height_bounds' in cloud:
            low,high=np.asarray(cloud['height_bounds'])-(0 if cloud.get('local_frame') else camera_frame(entry))
        ax.axhspan(low,high,color=api.COLORS['Ours'],alpha=.07,zorder=0)
        ax.axhline(low,color=api.COLORS['Ours'],lw=.8,ls='--');ax.axhline(high,color=api.COLORS['Ours'],lw=.8,ls='--')
        center=np.median(p[core],axis=0) if core.any() else np.median(sample,axis=0)
        # Componentwise medians are not rotation invariant: transform the
        # stored F_o median, rather than silently recomputing a different one.
        stored=cloud.get('center_world')
        if stored is not None and np.isfinite(stored).all():
            if cloud.get('local_frame',False):center=np.asarray(stored)
            else:
                xy=view.points([stored[:2]])[0] if view.valid else stored[:2]
                center=np.r_[xy,stored[2]-camera_frame(entry)]
        ax.scatter(center[1],center[2],s=55,marker='*',c=AMBER,edgecolors=INK,lw=.5,zorder=7)
        lo,hi=np.quantile(sample[:,[1,2]],[.01,.99],axis=0)
        ax.add_patch(Rectangle(lo,*(hi-lo),fill=False,ec='#C84B31',ls=':',lw=1.3,alpha=.85))
        span=max(float(max(hi-lo)),.65);c=(lo+hi)/2
        ax.set_xlim(c[0]-span*.62,c[0]+span*.62);ax.set_ylim(c[1]-span*.62,c[1]+span*.62)
        ax.text(.97,low,'$Q_z(0.35)$',transform=ax.get_yaxis_transform(),ha='right',va='bottom',fontsize=8.5,color=api.COLORS['Ours'])
        ax.text(.97,high,'$Q_z(0.85)$',transform=ax.get_yaxis_transform(),ha='right',va='bottom',fontsize=8.5,color=api.COLORS['Ours'])
    else:
        ax.text(.5,.5,'本关键帧无已发布动态点簇',ha='center',transform=ax.transAxes,fontsize=8.5)
    ax.text(.02,.98,cloud['source'],transform=ax.transAxes,va='top',fontsize=8.5,color=INK,
            bbox=dict(fc='white',ec='none',alpha=.9,pad=2))
    ax.set_xlabel('左向位置 / m');ax.set_ylabel('相机相对高度 / m');ax.set_aspect('equal',adjustable='box')
    handles=[Line2D([0],[0],ls='',marker='o',c='#C84B31',ms=4,label='区间外点'),
             Line2D([0],[0],ls='',marker='o',c=api.COLORS['Ours'],ms=4,label='中部采样点'),
             Line2D([0],[0],ls='',marker='*',c=AMBER,ms=7,label='中位数')]
    ax.legend(handles=handles,loc='lower left',bbox_to_anchor=(0,1.015),ncol=3,fontsize=8.5,
              frameon=False,handletextpad=.25,columnspacing=.7)


def frs_polygon(ax,case,d,index,entry,cloud,mode,api):
    fields=['frs_center_x','frs_center_y','frs_horizon_1_5s_hx','frs_horizon_1_5s_hy']
    if all(f in d and np.isfinite(d[f][index]) for f in fields) and d[fields[2]][index]>0 and d[fields[3]][index]>0:
        cx,cy,hx,hy=[d[f][index] for f in fields];rect=np.array([[cx-hx,cy-hy],[cx+hx,cy-hy],[cx+hx,cy+hy],[cx-hx,cy+hy]])
        if case['view'].valid:rect=case['view'].points(rect)
        provenance='记录 FRS';center=np.array([cx,cy]);center=case['view'].points([center])[0] if case['view'].valid else center
    elif mode=='illustrative':
        xy=np.array([d['obs_x'][index],d['obs_y'][index]]);v=np.array([d['frs_vx'][index],d['frs_vy'][index]])
        if not np.isfinite(v).all():return '未记录 FRS 几何'
        tau=.5;center=xy+tau*v
        # Derived from measured point support plus EXPLICIT illustrative bounds.
        pc=np.asarray(cloud['points_world']);chosen=cloud.get('selected',np.zeros(len(pc),bool))
        if chosen.any() and not cloud.get('local_frame',False):half=.5*(np.quantile(pc[chosen,:2],.95,axis=0)-np.quantile(pc[chosen,:2],.05,axis=0))
        else:half=np.array([.20,.20])
        half=np.maximum(half,.08)+.03+tau*.05+.5*tau*tau*.15
        hx,hy=half;cx,cy=center;rect=np.array([[cx-hx,cy-hy],[cx+hx,cy-hy],[cx+hx,cy+hy],[cx-hx,cy+hy]])
        if case['view'].valid:rect=case['view'].points(rect);center=case['view'].points([center])[0]
        provenance='FRS 传播示意\n（非记录输出）'
    else:return '未记录 FRS 几何'
    ax.add_patch(Polygon(rect,closed=True,facecolor=AMBER,edgecolor=ORANGE,lw=1.3,alpha=.12,zorder=1))
    ax.add_patch(Polygon(rect,closed=True,fill=False,edgecolor=ORANGE,lw=1.3,ls='--',zorder=2))
    p=np.array([d['obs_x'][index],d['obs_y'][index]]);p=case['view'].points([p])[0] if case['view'].valid else p
    ax.annotate('',center,p,arrowprops=dict(arrowstyle='->',color=ORANGE,lw=1),zorder=3)
    return provenance


def bev_panel(ax,entry,cloud,case,api,frs_mode='illustrative',show_body=True):
    api.axes_style(ax);view=case['view'];coords=[]
    for name in ['Baseline','Ours']:
        d=case['series'][name]
        if not len(d['t']):continue
        xy=np.c_[d['obs_x'],d['obs_y']];xy=view.points(xy) if view.valid else xy
        _,path=api.separated(d['t'],xy,d['track_id'])
        ax.plot(path[:,0],path[:,1],c=api.COLORS[name],label=api.LABELS[name],**api.method_curve(name),**api.method_marks(name,8))
        coords.extend(xy.tolist())
    d=case['series']['Ours'];relative=entry['t_msg']-case['origin'];k=int(np.argmin(abs(d['t']-relative)))
    p=np.array([d['obs_x'][k],d['obs_y'][k]]);p=view.points([p])[0] if view.valid else p
    ax.scatter(*p,marker='*',s=60,c=AMBER,edgecolors=INK,lw=.45,zorder=9,label='当前测心')
    source=frs_polygon(ax,case,d,k,entry,cloud,frs_mode,api)
    if view.valid:
        if show_body:
            ax.scatter(*view.base,s=55,facecolors='white',edgecolors=api.COLORS['Ours'],lw=1.1,zorder=7)
            tip=view.base+.14*np.array([np.cos(view.base_heading),np.sin(view.base_heading)])
            ax.annotate('',tip,view.base,arrowprops=dict(arrowstyle='->',lw=1,color=api.COLORS['Ours']))
            ax.text(-.04,-.20,'Slash',fontsize=8.5,color=api.COLORS['Ours'])
        ax.scatter([0],[0],s=24,marker='D',c=INK,zorder=8)
        ax.annotate('',(.23,0),(0,0),arrowprops=dict(arrowstyle='-|>',lw=1,color=INK))
        ax.text(.01,-.10,'相机前向',fontsize=8.5)
    ax.text(.02,.98,source,transform=ax.transAxes,va='top',fontsize=8.5,color=ORANGE)
    ax.set_xlabel('前向距离 / m');ax.set_ylabel('左向距离 / m');ax.set_aspect('equal',adjustable='box')
    # Include the actual drawn forecast envelope without altering trajectory coordinates.
    ax.relim();ax.autoscale_view();x0,x1=ax.get_xlim();y0,y1=ax.get_ylim()
    ax.set_xlim(min(x0,-.15),max(x1,1.45));ax.set_ylim(min(y0,-.4),max(y1,.6))
    ax.legend(loc='lower right',frameon=False,fontsize=8.5)
    return source


def intervals(d):
    t=d['t'];out=[]
    if not len(t):return out
    for i,ti in enumerate(t):
        width=min(float(t[i+1]-ti),.22) if i+1<len(t) else .08
        coast=d.get('is_coast',np.full(len(t),np.nan))[i]
        dynamic=d.get('is_dynamic',np.full(len(t),np.nan))[i]
        state='coast' if coast==1 else ('dynamic' if dynamic==1 else ('static' if np.isfinite(dynamic) else 'unknown'))
        ident=int(d['track_id'][i]);end=ti+max(width,.015)
        if out and out[-1][2:]==(state,ident) and ti-out[-1][1]<=.04:
            out[-1]=(out[-1][0],end,state,ident)
        else:out.append((ti,end,state,ident))
    return out


def state_timeline(ax,case,api,all_methods=False):
    api.axes_style(ax);names=['Baseline','NoSem','Ours'] if all_methods else ['Baseline','Ours']
    for j,name in enumerate(names):
        y=len(names)-1-j;d=case['series'][name]
        for a,b,state,ident in intervals(d):
            color=api.COLORS[name] if state=='dynamic' else (AMBER if state=='coast' else ('white' if state=='unknown' else '#E5E7EB'))
            ax.add_patch(Rectangle((a,y-.22),b-a,.44,fc=color,ec='#9CA3AF' if state=='unknown' else 'white',lw=.25,hatch='//' if state=='unknown' else None))
        # ID labels describe identifiers, not a fictitious vertical physical quantity.
        segments=[]
        for a,b,state,ident in intervals(d):
            if segments and segments[-1][2]==ident and a-segments[-1][1]<=.35:segments[-1]=(segments[-1][0],b,ident)
            else:segments.append((a,b,ident))
        for a,b,ident in segments:
            if b-a>.35:
                ax.text((a+b)/2,y+.29,('ID 未记录' if np.any(d.get('track_id_recorded',np.ones(len(d['t'])))==0) else 'ID '+str(ident)),ha='center',va='bottom',fontsize=8.5,color=INK)
    ax.set_yticks(range(len(names)),[api.LABELS[n] for n in names[::-1]])
    ax.set_ylim(-.45,len(names)-.35);ax.grid(axis='y',visible=False)
    ax.set_xlim(case['window'][0]-case['origin'],case['window'][1]-case['origin']);ax.set_xlabel('时间 / s')
    handles=[Rectangle((0,0),1,1,fc='#E5E7EB',label='非动态'),Rectangle((0,0),1,1,fc=api.COLORS['Ours'],label='动态（方法色）'),Rectangle((0,0),1,1,fc=AMBER,label='保活'),Rectangle((0,0),1,1,fc='white',ec='#9CA3AF',label='未记录候选')]
    ax.legend(handles=handles,ncol=4,frameon=False,loc='lower left',bbox_to_anchor=(0,1.20),fontsize=8.5)


def aligned_temporal(case,entries,out,api,all_methods=False):
    scene=case['scene'];fig,axes=plt.subplots(2,1,figsize=(8.1,5.0),sharex=True,constrained_layout=True,gridspec_kw={'height_ratios':[2.8,1.15]})
    api.temporal_panel(axes[0],case,'velocity',all_methods)
    axes[0]._panel_caption.remove()
    api.panel_caption(axes[0],'(a) 速度响应与关键帧时刻',offset=22)
    state_timeline(axes[1],case,api,all_methods)
    api.panel_caption(axes[1],'(b) 候选 ID 与动静判定')
    for e in entries:
        t=e['t_msg']-case['origin']
        for ax in axes:ax.axvline(t,color='#6B7280',lw=.85,ls='--',zorder=1)
        axes[0].text(t,.98,'$'+e['label'][0]+'_{'+e['label'][1:]+'}$',transform=axes[0].get_xaxis_transform(),ha='center',va='top',fontsize=9.5,color=INK,bbox=dict(fc='white',ec='none',alpha=.8))
    api.save(fig,out/('fig2_'+scene+'_temporal'))
    for kind in ['velocity','state']:
        fig,ax=plt.subplots(figsize=(8.1,3.25 if kind=='velocity' else 2.6),constrained_layout=True)
        if kind=='velocity':
            api.temporal_panel(ax,case,'velocity',all_methods);ax.set_xlabel('时间 / s');ax._panel_caption.set_position((0,-44))
        else:
            state_timeline(ax,case,api,all_methods);api.panel_caption(ax,'候选 ID 与动静判定')
        for e in entries:ax.axvline(e['t_msg']-case['origin'],color='#6B7280',lw=.85,ls='--',zorder=1)
        api.save(fig,out/(scene+'_'+kind))


def entries_for(case,manifest):
    entries=[dict(e) for e in manifest.get('keyframes',[]) if e.get('scene')==case['scene']]
    if not entries:
        d=case['series']['Ours'];times=d['t']
        entries=[dict(scene=case['scene'],label='t'+str(i+1),t_msg=case['origin']+float(times[int(f*(len(times)-1))]),schematic=True) for i,f in enumerate([.35,.65])]
    for e in entries:
        if 't_msg' not in e:e['t_msg']=case['origin']+e.get('t_rel',0.)
    return entries[:2]


def build_report(cases,out,root,args,api):
    path=args.keyframes_config or root/'keyframes_v5/manifest.json'
    if path.exists():manifest=json.loads(path.read_text());base=path.parent
    else:manifest={};base=root
    figure_provenance={}
    captions=[]
    for case in cases:
        entries=entries_for(case,manifest);scene=case['scene'];panels=[]
        for e in entries:
            if args.rgb_image_path:e['rgb_image_path']=str(args.rgb_image_path.resolve())
            if args.depth_image_path:e['depth_image_path']=str(args.depth_image_path.resolve())
            panels.append((e,read_cloud(e,base)))
        fig,axes=plt.subplots(len(panels),3,figsize=(10.8,7.5),constrained_layout=True,squeeze=False)
        sources=[]
        for row,(entry,cloud) in enumerate(panels):
            rgba_panel(axes[row,0],entry,base,api)
            cloud_panel(axes[row,1],entry,cloud,case,api)
            source=bev_panel(axes[row,2],entry,cloud,case,api,args.frs_mode,not args.hide_body)
            relative=entry['t_msg']-case['origin']
            # Match the RGB 4:3 panel box while preserving equal metric scales.
            for ax in axes[row,1:]:
                xl=ax.get_xlim();yl=ax.get_ylim();cx=(xl[0]+xl[1])/2;cy=(yl[0]+yl[1])/2
                width=max(xl[1]-xl[0],(yl[1]-yl[0])/.75)
                ax.set_xlim(cx-width/2,cx+width/2);ax.set_ylim(cy-.75*width/2,cy+.75*width/2)
                ax.set_aspect('equal',adjustable='box')
            for col,word in enumerate(['RGB 与内缩框','候选点簇与高度分位','相机局部 BEV']):
                api.panel_caption(axes[row,col],'('+chr(97+row*3+col)+') '+word,offset=44)
            axes[row,0].text(.02,1.035,entry['label']+' = %.2f s'%relative,transform=axes[row,0].transAxes,fontsize=10.5,color=INK)
            sources.append(dict(label=entry['label'],t_rel=relative,cloud_source=cloud['source'],frs_source=source,
                                schematic_cloud=bool(cloud.get('schematic',False)),cloud_points=int(len(cloud['points_world']))))
        api.save(fig,out/('fig1_'+scene+'_multiview'))
        # Single panels keep identical data and conventions for LaTeX composition.
        for entry,cloud in panels:
            for name in ['rgb','cloud','bev']:
                fig,ax=plt.subplots(figsize=(4.3,3.55),constrained_layout=True)
                if name=='rgb':rgba_panel(ax,entry,base,api)
                elif name=='cloud':cloud_panel(ax,entry,cloud,case,api)
                else:bev_panel(ax,entry,cloud,case,api,args.frs_mode,not args.hide_body)
                api.save(fig,out/(scene+'_'+entry['label']+'_'+name))
        aligned_temporal(case,entries,out,api,args.show_nosem)
        figure_provenance[scene]=sources
        captions.append(scene+' 联合图：同一关键时刻的 RGB 画面、检测器回放动态候选点云及相机局部 BEV。RGB 为原始记录，二维框为同模型离线推理；点云优先采用隔离 ROS 域中检测器实际发布的输出。蓝色点为框内候选点的 35%～85% 高度分位采样（非人体语义躯干），星号为其分量中位数；这不等于恢复原始历史 pcHist 点簇。')
        captions.append(scene+' 时序图：上图给出 KF 与下游 FRS 速度分量，并以 t1、t2 标出联合图对应时刻；下图每行代表一种方法，矩形颜色表示原 CSV 中的动静判定与保活状态，文字直接标注候选 ID，空白表示未记录候选，不把空白自动解释为遮挡。')
    notes='''\n坐标：F_o 为局部里程计系（工程 world），F_m 为地图系，F_b 为机体系。BEV 使用固定参考相机的局部水平投影；机体位置采用记录 TF，可用 --hide-body 隐藏。点云正视投影横轴为相机左向位置，纵轴为相机相对高度。\n数据来源：相机驱动不发布点云也不影响检测器从深度图生成点云。filtered_depth_cloud 是过滤点云，dynamic_point_cloud 是落在动态框内的点；并非逐点运动真值，可能混入框内背景。35%～85% 区间是高度分位数，不是人工人体标注。\nFRS：历史 CSV 未记录预测中心且半轴为零。illustrative 模式的框明确标为传播示意，不是控制器真实预测。示意公式 c=p+v*tau，h=半个点云 5%~95% 平面跨度+e_p+tau*e_v+0.5*tau^2*a；tau=0.5s、e_p=0.03m、e_v=0.05m/s、a=0.15m/s^2 为示意参数，不用于性能评价。--frs-mode recorded 仅画有记录的预测框，--frs-mode omit 隐藏预测框。\n工况核对：恢复的关键帧显示坐姿人员与椅子一起横向移动；不能直接描述为站立行人摆臂。应将当前数据描述为目标横移/往返运动，若要验证真实行走与遮挡，需另录对应工况。完整组当前无 Coast 样本，不据此宣称遮挡保活收益。\n建议正文：多视角关键帧将二维语义候选、三维前景点支持、高度分位采样（非人体语义躯干）与局部运动输出对应起来，直观展示当前感知链路的处理过程。时序图揭示不同配置的动态判定差异以及下游平滑的换向滞后；无独立真值时不把曲线更平滑等同于速度更准确。\n'''
    (out/'multiview_captions.txt').write_text('\n\n'.join(captions)+notes)
    (out/'multiview_provenance.json').write_text(json.dumps(figure_provenance,ensure_ascii=False,indent=2))
    imgs=[]
    for case in cases:imgs += ['fig1_'+case['scene']+'_multiview','fig2_'+case['scene']+'_temporal']
    body=''.join('<figure><img src="'+i+'.png"><figcaption>'+i+'</figcaption></figure>' for i in imgs)
    import html
    (out/'index.html').write_text('<meta charset="utf-8"><title>真机感知多视角图组</title><style>body{max-width:1350px;margin:32px auto;color:#263444;font-family:serif}img{width:100%}pre{white-space:pre-wrap;line-height:1.7}figure{margin:30px 0}</style><h1>真机感知 · 同步多视角与状态时间线</h1>'+body+'<pre>'+html.escape('\n\n'.join(captions)+notes)+'</pre>')
    print('Multiview report:',out)
