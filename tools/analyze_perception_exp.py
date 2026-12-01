#!/usr/bin/env python3
"""Camera-local BEV and auditable ablations. No ROS required for plotting.

Input: existing frames.csv/sys_perf.csv; optional bag-extracted base_poses.csv
and static_transforms.json. Output: combined AND separate panels, PNG/PDF/SVG,
metrics.csv, manifest.json, captions.txt, and index.html.

Coordinates: CSV obs_x/y are in F_o (world), NOT F_m. A frozen, horizontal
camera frame at the first common observation is used, so a trajectory retains
its physical temporal meaning. X is forward, Y left. Camera optical +Z is
camera_link +X. Only planar x/y are available: this is a horizontal SE(2)
projection, not a full 3D optical-frame transform. Base odometry and the recorded extrinsic define the camera pose only;
no robot body position or calibration inset is drawn.

Missing values remain NaN. Missing FRS dimensions are never fabricated.
No ground truth means no precision/recall, ID-switch accuracy or speed RMSE.
Cross-method candidate association is only a visualization aid.
"""
import argparse
import csv
import hashlib
import html
import json
import subprocess
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
from matplotlib.patches import Polygon
import numpy as np

COLORS = {'Baseline': '#C84B31', 'NoSem': '#0D9488', 'Ours': '#0F4C81'}
LABELS = {'Baseline': '基础组', 'NoSem': '去语义组', 'Ours': '完整组'}
SCENES = {'S1': '目标横移', 'S2': '目标往返'}
STYLE = {}
# Color AND marker encode method; line style distinguishes KF/FRS in time plots.
METHOD_MARKERS = {'Baseline':'o', 'NoSem':'s', 'Ours':'^'}
def method_marks(name, every=7):
    return dict(marker=METHOD_MARKERS[name], markersize=3.1 if name=='Ours' else 3.5,
                markerfacecolor='white', markeredgewidth=.8, markevery=every,
                zorder={'Baseline':6,'NoSem':5,'Ours':4}[name])


def style(zh_path=None, latin_path=None):
    for path in (zh_path, latin_path):
        if path:
            font_manager.fontManager.addfont(path)
    # Register distro fonts which an older Matplotlib cache may omit.
    for candidate in ['SimSun', 'Noto Serif CJK SC', 'AR PL SungtiL GB']:
        try:
            path = subprocess.check_output(['fc-match',candidate,'-f','%{file}'], text=True).strip()
            if path and Path(path).is_file():font_manager.fontManager.addfont(path)
        except (OSError,subprocess.SubprocessError):pass
    available = {f.name for f in font_manager.fontManager.ttflist}
    zh = (font_manager.FontProperties(fname=zh_path).get_name() if zh_path else
          next((s for s in ['SimSun', 'Noto Serif CJK SC', 'AR PL UMing CN', 'AR PL SungtiL GB',
                             'WenQuanYi Zen Hei'] if s in available), None))
    if zh is None:
        raise RuntimeError('缺少中文字体；请传入 --zh-font /path/to/simsun.ttc')
    latin = (font_manager.FontProperties(fname=latin_path).get_name() if latin_path else
             next((s for s in ['Times New Roman', 'DejaVu Serif'] if s in available)))
    # Latin first: English/digits use serif; Chinese glyphs fall back to SimSun.
    plt.rcParams.update({'font.family': [latin, zh], 'mathtext.fontset': 'stix',
        'pdf.fonttype': 42, 'ps.fonttype': 42, 'svg.fonttype': 'path',
        'axes.unicode_minus': False, 'font.size': 9.5, 'axes.titlesize': 10.5,
        'axes.labelsize': 9.5, 'xtick.labelsize': 8.5, 'ytick.labelsize': 8.5,
        'legend.fontsize': 8.5, 'axes.linewidth': .9, 'axes.edgecolor':'#374151', 'xtick.color':'#56616F', 'ytick.color':'#56616F', 'text.color':'#263444', 'axes.labelcolor':'#374151', 'figure.facecolor': 'white',
        'savefig.facecolor': 'white', 'axes.facecolor':'white'})
    STYLE.update(chinese=zh, latin=latin, chinese_exact_simsun=zh == 'SimSun')


def read_csv(path):
    path = Path(path)
    if not path.exists():
        return []
    out = []
    with path.open(newline='') as f:
        for row in csv.DictReader(f):
            parsed = {}
            for k, v in row.items():
                try:
                    parsed[k] = float(v)
                except (ValueError, TypeError):
                    parsed[k] = np.nan
            # Older CSVs may lack auxiliary fields; NaN means unrecorded.
            if 't_msg' not in parsed: parsed['t_msg']=parsed.get('t_wall',np.nan)
            if 't_wall' not in parsed: parsed['t_wall']=parsed.get('t_msg',np.nan)
            parsed['track_id_recorded']=float('track_id' in parsed and np.isfinite(parsed['track_id']))
            parsed.setdefault('track_id',0.)
            for axis in ['x','y']: parsed.setdefault('obs_'+axis,parsed.get('raw_box_'+axis,np.nan))
            for field in ['kf_vx','kf_vy','frs_vx','frs_vy','is_dynamic','is_coast']:
                parsed.setdefault(field,np.nan)
            out.append(parsed)
    return out


def val(row, key):
    return row.get(key, np.nan)


def axes_style(ax):
    for s in ['top', 'right']:
        ax.spines[s].set_visible(False)
    ax.grid(True, color='#E5E7EB', linestyle='--', alpha=.8, lw=.6)
    ax.set_axisbelow(True)
    ax.tick_params(direction='in', length=3, width=.65)


def method_curve(name):
    """Publication palette: method color/marker/line style are consistent."""
    return {'Ours':dict(lw=1.9,linestyle='-',alpha=1.),
            'NoSem':dict(lw=1.5,linestyle='-.',alpha=1.),
            'Baseline':dict(lw=1.3,linestyle=':',alpha=.85)}[name]

def panel_caption(ax, text, offset=44):
    annotation=ax.annotate(text,xy=(.5,0),xycoords='axes fraction',
        xytext=(0,-offset),textcoords='offset points',ha='center',va='top',
        fontsize=10.5,annotation_clip=False)
    annotation.set_in_layout(True)
    ax._panel_caption=annotation


def save(fig, out):
    for ext in ['png', 'pdf', 'svg']:
        fig.savefig(str(out) + '.' + ext, dpi=300, bbox_inches='tight')
    plt.close(fig)


def yaw(q):
    x, y, z, w = q
    return np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def rotation(a):
    return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])


class CameraBEV:
    """SE(2) interface. T_oc = T_ob @ T_bc (camera_link x-forward).

    supply --camera-extrinsic JSON with keys translation:[x,y,z] and
    quaternion:[qx,qy,qz,qw] to override bag TF with a measured T_bc.
    If no poses/TF exist, retain F_o coordinates; do NOT invent camera/base.
    """
    def __init__(self, pose_path, tf_path, t_ref, override=None):
        self.valid = False
        self.reason = '无位姿或相机外参：保留 F_o 坐标，不绘制虚构相机/机体'
        poses = read_csv(pose_path)
        transforms = json.loads(Path(tf_path).read_text()) if Path(tf_path).exists() else []
        ext = override or next((t for t in transforms if t['parent'] == 'base_link'
                               and t['child'] == 'camera_link'), None)
        if not poses or ext is None:
            return
        poses = sorted(poses, key=lambda p: p['t_msg'])
        stamps = np.array([p['t_msg'] for p in poses])
        if t_ref < stamps[0]-.3 or t_ref > stamps[-1]+.3:
            self.reason = '参考时刻不在里程计覆盖范围：保留 F_o 坐标'
            return
        bx = np.interp(t_ref, stamps, [p['x'] for p in poses])
        by = np.interp(t_ref, stamps, [p['y'] for p in poses])
        headings = np.unwrap([yaw([p[k] for k in ['qx','qy','qz','qw']]) for p in poses])
        ba = np.interp(t_ref, stamps, headings)
        self.origin = np.array([bx, by]) + rotation(ba) @ np.array(ext['translation'][:2])
        self.heading = ba + yaw(ext['quaternion'])
        self.base = self.points(np.array([[bx, by]]))[0]
        self.base_heading = ba-self.heading
        self.valid = True
        self.reason = '首个共同观测时刻的固定相机局部水平投影；相机位姿按记录的里程计与 TF 计算'
        self.extrinsic = ext
        self.reference_time = t_ref
        xy = np.array([[p['x'], p['y']] for p in poses])
        self.base_motion_m = float(np.max(np.linalg.norm(xy-xy[0], axis=1)))

    def points(self, xy):
        return (np.asarray(xy)-self.origin) @ rotation(self.heading)

    def vectors(self, vv):
        return np.asarray(vv) @ rotation(self.heading)


def dedup(rows):
    # Marker publication timer may repeat a depth timestamp. Count each
    # (source timestamp, track id) once; retain the latest available state.
    out = {}
    for r in sorted(rows, key=lambda r: r['t_wall']):
        if np.isfinite(val(r, 't_msg')) and r['t_msg'] > 0:
            out[(r['t_msg'], r['track_id'])] = r
    return list(out.values())


def reference_track(rows):
    ids = {r['track_id'] for r in rows}
    def score(i):
        rs = [r for r in rows if r['track_id'] == i]
        return sum(val(r,'is_dynamic') == 1 for r in rs), len(rs)
    target = max(ids, key=score)
    return target, sorted([r for r in rows if r['track_id'] == target], key=lambda r:r['t_msg'])


def match_candidate(rows, reference, gate=.6):
    """Visualization-only association to reference track; no fabricated GT IDs.

    Use a single nearest measured timestamp within 0.18s; no interpolation
    through occlusions. Re-select the nearest candidate within a spatial gate.
    """
    rt = np.array([r['t_msg'] for r in reference])
    grouped = {}
    for r in rows:
        grouped.setdefault(r['t_msg'], []).append(r)
    selected = []
    for t, rs in sorted(grouped.items()):
        k = int(np.argmin(abs(rt-t)))
        if abs(rt[k]-t) > .18:
            continue
        xy = np.array([val(reference[k], 'obs_x'), val(reference[k], 'obs_y')])
        distances = [np.linalg.norm(np.array([val(r,'obs_x'),val(r,'obs_y')])-xy) for r in rs]
        i = int(np.argmin(distances))
        if distances[i] <= gate:
            selected.append(rs[i])
    return selected


def series(rows, origin):
    rows = sorted(rows, key=lambda r:r['t_msg'])
    keys = set().union(*(r.keys() for r in rows)) if rows else set()
    d = {k:np.array([val(r,k) for r in rows]) for k in keys}
    d['t'] = np.array([r['t_msg']-origin for r in rows])
    return d


def separated(t, values, ids=None, max_gap=.45):
    """Break lines at missing observations or ID changes; never bridge a loss."""
    t, values = np.asarray(t), np.asarray(values)
    cuts = np.diff(t) > max_gap
    if ids is not None:
        cuts |= np.diff(ids) != 0
    tx, vx = [], []
    for i in range(len(t)):
        if i and cuts[i-1]:
            tx.append(np.nan); vx.append(np.full_like(values[i], np.nan, dtype=float))
        tx.append(t[i]); vx.append(values[i])
    return np.array(tx), np.array(vx)


def event_windows(d):
    """Confirmed sign changes in estimated world-X KF velocity, not GT turns.
    Two or more observations spanning >=0.25s, threshold 0.1 m/s.
    No assertion that an isolated reversal is an arm-swing error.
    """
    t = d['t']; v = d.get('kf_vx', np.full(len(t),np.nan))
    previous = 0; events = []; candidate = 0; start = 0; count = 0
    for ti, vi in zip(t,v):
        sign = int(np.sign(vi)) if np.isfinite(vi) and abs(vi)>.1 else 0
        if not sign:
            continue
        if sign != candidate:
            candidate, start, count = sign, ti, 1
        else:
            count += 1
        if count >= 2 and ti-start >= .25 and sign != previous:
            if previous:
                events.append((max(0,start-.15),ti+.15))
            previous=sign
    return events


def draw_camera(ax, view):
    """Only the camera origin and forward direction appear in the BEV."""
    if not view.valid:
        return
    ink = '#344152'
    ax.scatter([0], [0], s=25, marker='D', c=ink, zorder=8)
    ax.annotate('', (.23, 0), (0, 0),
                arrowprops=dict(arrowstyle='-|>', color=ink, lw=1))
    ax.text(.03, -.085, '相机前向', fontsize=8.5, color=ink)


def bev_panel(ax, case, show_nosem=False):
    axes_style(ax); view=case['view']; coordinates=[]; plotted={}
    order=['Baseline','NoSem','Ours'] if show_nosem else ['Baseline','Ours']
    for name in order:
        d=case['series'][name]
        if not len(d['t']): continue
        xy=np.column_stack([d['obs_x'],d['obs_y']])
        good=np.isfinite(xy).all(axis=1)
        if not good.any():continue
        d={key:value[good] for key,value in d.items()}
        xy=xy[good]
        if view.valid: xy=view.points(xy)
        coordinates.extend(xy.tolist())
        plotted[name]=(d,xy)
        _, path=separated(d['t'],xy,d['track_id'])
        ax.plot(path[:,0],path[:,1],color=COLORS[name],
                label=LABELS[name],**method_curve(name),**method_marks(name,9 if name=='Ours' else 6))
        if name=='Ours':
            ax.scatter(*xy[0],s=34,facecolor='#3B8A72',edgecolor='white',lw=.65,zorder=7,label='起点')
            ax.scatter(*xy[-1],s=31,marker='s',c='#C79548',edgecolors='white',lw=.65,zorder=7,label='末点')
            
            
            coast=d.get('is_coast',np.zeros(len(xy)))==1
            if coast.any(): ax.scatter(xy[coast,0],xy[coast,1],s=26,marker='s',facecolors='none',edgecolors='#EA580C',zorder=8)
            # Only measured center+extents qualify as FRS geometry. Existing
            # CSV has no center: speed extrapolation is NOT the actual FRS.
            fields=['frs_center_x','frs_center_y','frs_horizon_1_5s_hx','frs_horizon_1_5s_hy']
            if all(k in d for k in fields):
                valid=np.flatnonzero(np.isfinite(d[fields[0]]) & (d[fields[2]]>0) & (d[fields[3]]>0))
                for k in valid[::max(1,len(valid)//2)][:2]:
                    cx,cy,hx,hy=[d[f][k] for f in fields]
                    rect=np.array([[cx-hx,cy-hy],[cx+hx,cy-hy],[cx+hx,cy+hy],[cx-hx,cy+hy]])
                    if view.valid:rect=view.points(rect)
                    ax.add_patch(Polygon(rect,closed=True,facecolor='#F59E0B',edgecolor='#EA580C',alpha=.12,lw=1.3))
                    coordinates.extend(rect.tolist())
    draw_camera(ax,view)
    draw_trajectory_detail(ax,plotted)
    if coordinates:
        coords=np.vstack([coordinates,[[0,0]]]) if view.valid else np.asarray(coordinates)
        lo=coords.min(axis=0)-.17;hi=coords.max(axis=0)+.21
        # Leave room for camera/body labels without modifying geometry.
        if view.valid:lo=np.minimum(lo,[-.10,-.40]);hi=np.maximum(hi,[.28,.65])
        ax.set_xlim(lo[0],hi[0]);ax.set_ylim(lo[1],hi[1])
    ax.set_aspect('equal',adjustable='box');ax.set_anchor('N')
    ax.set_xlabel('前向距离 / m' if view.valid else r'$F_o$ 系 $X$ / m')
    ax.set_ylabel('左向距离 / m' if view.valid else r'$F_o$ 系 $Y$ / m')
    panel_caption(ax,('(a) ' if case['scene']=='S1' else '(b) ')+case['scene']+' '+SCENES[case['scene']])
    ax.legend(loc='upper left',bbox_to_anchor=(.015,1.025),frameon=False,ncol=2,columnspacing=1.1,handlelength=2,fontsize=8.5)


def draw_trajectory_detail(ax, plotted):
    """Zoom actual coordinates; no spatial offsets or display-only smoothing."""
    if 'Baseline' not in plotted or 'Ours' not in plotted:
        return
    db,xb=plotted['Baseline'];do,xo=plotted['Ours']
    common,ib,io=np.intersect1d(db['t'],do['t'],return_indices=True)
    if not len(common):return
    # Select a visible comparison region at the same recorded source time.
    k=int(np.argmax(np.linalg.norm(xb[ib]-xo[io],axis=1)))
    tmid=common[k]
    segments={}
    for name,(d,xy) in plotted.items():
        chosen=np.flatnonzero(abs(d['t']-tmid)<=.48)
        if len(chosen):segments[name]=(d,xy,chosen)
    allxy=np.vstack([xy[ix] for _,xy,ix in segments.values()])
    lo=allxy.min(axis=0)-.012;hi=allxy.max(axis=0)+.012
    center=(hi+lo)/2;span=max(float(max(hi-lo)),.07)
    lo=center-span/2;hi=center+span/2
    ins=ax.inset_axes([.055,.48,.43,.28])
    ins.set_facecolor('white')
    for name,(d,xy,ix) in segments.items():
        _,path=separated(d['t'][ix],xy[ix],d['track_id'][ix])
        ins.plot(path[:,0],path[:,1],color=COLORS[name],
                 **method_curve(name),**method_marks(name,3))
    ins.set_xlim(lo[0],hi[0]);ins.set_ylim(lo[1],hi[1])
    ins.set_aspect('equal',adjustable='box')
    ins.tick_params(labelsize=8.5,direction='in',length=2,pad=2)
    from matplotlib.ticker import MaxNLocator
    ins.xaxis.set_major_locator(MaxNLocator(2));ins.yaxis.set_major_locator(MaxNLocator(2))
    ins.set_title('轨迹局部放大 / m',fontsize=8.5,pad=4)
    ins.grid(True,color='#E5E7EB',lw=.6,ls='--',alpha=.8)
    for spine in ins.spines.values():spine.set_color('#4B5563');spine.set_linewidth(.8)
    indicator=ax.indicate_inset_zoom(ins,edgecolor='#98A5B4',alpha=.55,linewidth=.65)
    connectors=indicator.connectors if hasattr(indicator,'connectors') else indicator[1]
    for connector in connectors:
        if connector is not None:connector.set_visible(False)


def temporal_panel(ax,case,kind,show_nosem=False):
    axes_style(ax)
    names=['Baseline','NoSem','Ours'] if show_nosem else ['Baseline','Ours']
    for j,name in enumerate(names):
        d=case['series'][name];t=d['t'];c=COLORS[name]
        if not len(t):continue
        ids=d['track_id']
        if kind=='velocity':
            # Signed component exposes real direction changes, unlike speed magnitude.
            kf=np.column_stack([d['kf_vx'],d['kf_vy']]);frs=np.column_stack([d['frs_vx'],d['frs_vy']])
            if case['view'].valid:kf=case['view'].vectors(kf);frs=case['view'].vectors(frs)
            tx,v=separated(t,kf[:,1],ids)
            kf_style=method_curve(name).copy()
            if name=='Ours':kf_style.update(linestyle=(0,(2,2)),lw=1.3,alpha=.7)
            elif name=='NoSem':kf_style.update(lw=1.2,alpha=.7)
            ax.plot(tx,v,color=c,label=LABELS[name]+' KF',
                    **kf_style,**method_marks(name,9))
            # Legacy logger filled absent downstream tracks with zeros.
            # Never present a missing FRS estimate as measured zero velocity.
            frs[d.get('is_dynamic',np.zeros(len(t)))!=1,:]=np.nan
            if 'frs_valid' in d:frs[d['frs_valid']!=1,:]=np.nan
            tx,v=separated(t,frs[:,1],ids)
            if np.isfinite(v).any():
                ax.plot(tx,v,color=c,label=LABELS[name]+' FRS',
                        **method_curve(name),**method_marks(name,11))
        else:
            # Small step traces replace the dense barcode of the previous style.
            state=np.where(d.get('is_dynamic',np.zeros(len(t)))==1,2,0)
            state=np.where(d.get('is_coast',np.zeros(len(t)))==1,1,state)
            ax.axhline(j,color='#E5E7EB',zorder=0,lw=.6,ls='--')
            tx,sy=separated(t,j+.19*(state-1),ids,max_gap=.35)
            ax.step(tx,sy,where='post',color=c,lw=method_curve(name)['lw'],ls=method_curve(name)['linestyle'],alpha=method_curve(name)['alpha'],zorder=3)
            coast=state==1
            if coast.any():ax.scatter(t[coast],np.full(coast.sum(),j),s=16,c='#CB944A',marker='s',zorder=5)
            change=np.flatnonzero(np.diff(ids)!=0)+1
            ax.scatter(t[change],j+.19*(state[change]-1),marker='x',s=23,color='#9A5B50',lw=1,zorder=6)
    events=event_windows(case['series']['Ours']) if case['scene']=='S2' else []
    if kind=='velocity':
        ax.axhline(0,c='#AAB5C0',lw=.65)
        for a,b in events:ax.axvspan(a,b,color='#FEF3C7',alpha=.35,lw=0,zorder=0)
        if events:
            ax.text(.018,.96,'估计换向窗',transform=ax.transAxes,va='top',fontsize=8.5,color='#92652B')
        ax.set_ylabel('左向速度 / (m/s)' if case['view'].valid else '速度分量 / (m/s)')
        ax.legend(loc='lower right',bbox_to_anchor=(1,1.02),frameon=False,ncol=3)
    else:
        ax.set_yticks(range(len(names)),[LABELS[n] for n in names]);ax.set_ylim(-.43,len(names)-.57)
        ax.text(.012,1.17,'低位：非动态    中位：保活    高位：动态    ×：候选 ID 变化',
                transform=ax.transAxes,fontsize=8.5,color='#6B7280')
        ax.set_xlabel('时间 / s');ax.grid(axis='y',visible=False)
    panel_caption(ax,'(a) 速度响应与换向过渡' if kind=='velocity' else '(b) 动态判定与候选连续性',offset=22 if kind=='velocity' else 44)
    ax.set_xlim(case['window'][0]-case['origin'],case['window'][1]-case['origin'])


def metrics(rows,path,scene,name):
    unique=dedup(rows);groups={}
    for r in unique:groups.setdefault(r['t_msg'],[]).append(r)
    return {'scene':scene,'method':name,'raw_rows':len(rows),
        'source_timestamps':len(groups),'unique_track_samples':len(unique),
        'track_ids':len({r['track_id'] for r in unique}),
        'dynamic_timestamp_pct':100*np.mean([any(val(r,'is_dynamic')==1 for r in rs) for rs in groups.values()]),
        'coast_track_samples':sum(val(r,'is_coast')==1 for r in unique),
        'valid_frs_geometry_samples':sum(val(r,'frs_horizon_1_5s_hx')>0 and val(r,'frs_horizon_1_5s_hy')>0 for r in unique),
        'wall_minus_source_median_s':float(np.median([r['t_wall']-r['t_msg'] for r in unique])),
        'path':str(path)}


def discover(root):
    cases=[];all_metrics=[];sources=[]
    for scene in SCENES:
        methods={};paths={}
        for name,pattern in [('Baseline','*Baseline*'),('NoSem','*Ablation_NoSem*'),('Ours','*Ours*')]:
            found=sorted((root/('ablation_'+scene)).glob(pattern+'/frames.csv'))
            if not found:raise FileNotFoundError(scene+' '+name+' frames.csv')
            path=found[-1];paths[name]=path;methods[name]=read_csv(path);sources.append(path)
        original=sorted(root.glob(scene+'_*/analysis_inputs/base_poses.csv'))
        ref_id,reference=reference_track(dedup(methods['Ours']))
        # One shared source-time origin, never independently shift methods.
        origin=min(r['t_msg'] for rs in methods.values() for r in rs)
        lo=max(min(r['t_msg'] for r in rs) for rs in methods.values())
        hi=min(max(r['t_msg'] for r in rs) for rs in methods.values())
        selected={}
        for name,rows in methods.items():
            rows=dedup(rows)
            chosen=reference if name=='Ours' else match_candidate(rows,reference)
            selected[name]=series([r for r in chosen if lo<=r['t_msg']<=hi],origin)
            all_metrics.append(metrics([r for r in methods[name] if lo<=r['t_msg']<=hi],paths[name],scene,name))
        cases.append(dict(scene=scene,series=selected,origin=origin,window=(lo,hi),reference_id=int(ref_id),
                          pose_path=original[0] if original else root/'missing.csv'))
    return cases,all_metrics,sources


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--root',type=Path,default=Path('/data/robot_core/data/perception_exp'))
    ap.add_argument('--out-dir',type=Path)
    ap.add_argument('--zh-font');ap.add_argument('--latin-font')
    ap.add_argument('--camera-extrinsic',type=Path,help='JSON: T_base_camera, camera_link x-forward')
    ap.add_argument('--show-nosem',action='store_true')
    ap.add_argument('--keyframes-config',type=Path,help='Optional synchronized image/cloud manifest JSON')
    ap.add_argument('--rgb-image-path',type=Path,help='Optional explicit RGB image override')
    ap.add_argument('--depth-image-path',type=Path,help='Optional explicit depth image override')
    ap.add_argument('--frs-mode',choices=['recorded','illustrative','omit'],default='illustrative')
    ap.add_argument('--hide-body',action='store_true',help='Show camera only in multiview BEV')
    args=ap.parse_args();style(args.zh_font,args.latin_font)
    out=args.out_dir or args.root/'report_v5';out.mkdir(parents=True,exist_ok=True)
    cases,rows,sources=discover(args.root)
    override=json.loads(args.camera_extrinsic.read_text()) if args.camera_extrinsic else None
    for case in cases:
        pp=case['pose_path'];case['view']=CameraBEV(pp,pp.parent/'static_transforms.json',case['window'][0],override)
    fig,axs=plt.subplots(1,len(cases),figsize=(8.2,4.6),constrained_layout=True,squeeze=False)
    for ax,case in zip(axs[0],cases):bev_panel(ax,case,args.show_nosem)
    lo=np.min([ax.get_xlim()[0] for ax in axs[0]]); hi=np.max([ax.get_xlim()[1] for ax in axs[0]])
    bottom=np.min([ax.get_ylim()[0] for ax in axs[0]]); top=np.max([ax.get_ylim()[1] for ax in axs[0]])
    for ax in axs[0]:ax.set_xlim(lo,hi);ax.set_ylim(bottom,top)
    save(fig,out/'fig1_camera_bev')
    for case in cases:
        fig,ax=plt.subplots(figsize=(4.15,4.6),constrained_layout=True)
        bev_panel(ax,case,args.show_nosem);save(fig,out/(case['scene']+'_bev'))
        fig,axes=plt.subplots(2,1,figsize=(7.1,5.0),sharex=True,constrained_layout=True,
                              gridspec_kw={'height_ratios':[2.8,1]})
        for ax,kind in zip(axes,['velocity','state']):temporal_panel(ax,case,kind,args.show_nosem)
        save(fig,out/('fig2_'+case['scene']+'_temporal'))
        for kind in ['velocity','state']:
            fig,ax=plt.subplots(figsize=(7.1,2.8 if kind=='velocity' else 1.8),constrained_layout=True)
            temporal_panel(ax,case,kind,args.show_nosem)
            if kind=='velocity':
                ax.set_xlabel('时间 / s');ax._panel_caption.set_position((0,-44))
            save(fig,out/(case['scene']+'_'+kind))
    # All three ablations remain visible in a separate, uncluttered diagnostic.
    fig,axes=plt.subplots(1,2,figsize=(7.2,3),constrained_layout=True)
    for ax,scene in zip(axes,SCENES):
        axes_style(ax);rr=[r for r in rows if r['scene']==scene]
        ax.bar(range(3),[r['dynamic_timestamp_pct'] for r in rr],width=.57,
               color=[COLORS[r['method']] for r in rr])
        ax.set_xticks(range(3),[LABELS[r['method']] for r in rr]);ax.set_ylim(0,105)
        panel_caption(ax,('(a) ' if scene=='S1' else '(b) ')+scene+' '+SCENES[scene]);ax.set_ylabel('动态检出时间戳占比 / %')
        for i,r in enumerate(rr):ax.text(i,r['dynamic_timestamp_pct']+2,f"{r['dynamic_timestamp_pct']:.1f}",ha='center',fontsize=8.5)
    save(fig,out/'fig3_ablation_diagnostic')
    with (out/'metrics.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    captions='''图1 相机局部邻域内的行人水平 BEV 轨迹。S1 为单次通过，S2 为反复折返。
坐标说明：CSV 位于 F_o（工程 world），按共同观测起点的里程计与 T_base_camera 变换至固定相机局部水平系；X 前向、Y 左向，单位 m。不使用 F_m 地图坐标。菱形为相机光心，箭头为相机前向；图中不展示机体位置或安装标定。
图2 行人候选的速度响应与跟踪状态。虚线为 KF 速度，实线为下游 FRS 速度；各方法采用相同原始消息时间轴。下方分泳道展示动静判定和保活，空白表示未记录到有效候选，叉号表示空间匹配候选的 ID 变化，不等同于真值 ID-switch。
S2 浅橙色区间由估计速度的持续变号提取，仅作估计换向提示，不作为真实折返时刻或响应延迟真值。
图3 三组配置的动态检出时间戳占比。该占比描述输出行为，不是检出率或误检率，不用于独立评价优劣。
可用于正文：相机局部 BEV 与时序图共同展示了单次通过和反复折返过程中，局部轨迹、速度估计及动静判定的变化；不同配置的输出差异见消融诊断图。
现有数据不支持的结论：未记录独立行人真值，无法量化速度误差、误检/漏检率、真实换向响应时间。历史记录中未匹配到下游 FRS 的样本由旧记录器写为零，新图对非动态候选不把该零值当成速度估计。完整组未记录保活样本，不能用 S1/S2 宣称遮挡保活优于基础组。FRS 半轴全部为零、且无预测中心，不能绘制真实 FRS 矩形，原版固定 0.45 m 回退框已删除。
数据审计：回放时 t_wall 与 t_msg 分属接收时间和历史消息时间，原 latency_ms 不能作为算法时延。重复源时间戳按 (t_msg, track_id) 去重，各方法仅比较共同时间区间。
候选选择：完整组取动态判定样本最多的 ID；其他组按相近源时间（<=0.18 s）与空间门限（<=0.6 m）选取可视化对应候选。该关联不是标注真值，也不是检测准确度。
代码审计：publish3dBox 在逐框循环中未清空 line.points，使后续框包含前面框的顶点；历史 raw_box_x/y 因此可能混入其他目标，不用于测心抗抖动对比。需修正发布器并重新回放，才能评价原始中心与躯干中心的差异。
后续消融设计：当前三组仅切换几何分类器和语义开关，未独立移除躯干测心、Coast 和 FRS 平滑，不能声称完成上述四模块的独立消融。建议同一 bag、隔离 ROS_DOMAIN_ID、重复 3 次，记录配置/提交哈希与轨迹输出，并增加专门遮挡 S3；独立标注目标位置/可见性后计算位置及速度误差、误报/漏报、保活后重关联和处理时延。
'''
    (out/'captions.txt').write_text(captions)
    manifest={'fonts':STYLE,'palette':COLORS,'input_sha256':{str(p.relative_to(args.root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},
              'selection':{c['scene']:{'reference_id':c['reference_id'],'origin':c['origin'],'common_window':c['window'],
                   'selected_ids':{n:sorted(set(map(int,d.get('track_id',[])))) for n,d in c['series'].items()},
                   'transform':{k:v for k,v in vars(c['view']).items() if k not in ['origin','base']}} for c in cases}}
    (out/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    imgs=['fig1_camera_bev','fig2_S1_temporal','fig2_S2_temporal','fig3_ablation_diagnostic']
    body=''.join('<figure><img src="'+i+'.png"><figcaption>'+i+'</figcaption></figure>' for i in imgs)
    (out/'index.html').write_text('<meta charset="utf-8"><title>真机感知实验图表</title><style>body{max-width:1100px;margin:35px auto;font-family:serif;color:#172033}img{width:100%}pre{white-space:pre-wrap;line-height:1.8}figure{margin:28px 0}</style><h1>真机感知实验 · 审计与重绘</h1><p>源时间对齐 · 相机局部 BEV · 三组消融</p>'+body+'<pre>'+html.escape(captions)+'</pre>')
    import sys
    from perception_multiview import build_report
    build_report(cases,out,args.root,args,sys.modules[__name__])
    print('Output:',out)
    print('Fonts:',STYLE)
    for r in rows: print(r['scene'],r['method'],'unique source timestamps',r['source_timestamps'],'dynamic %',round(r['dynamic_timestamp_pct'],2))

if __name__=='__main__':
    main()
