#!/usr/bin/env python3
"""Analyze a complete fresh cohort; success-only time means never hide failures."""
import argparse,csv,hashlib,importlib.util,json,re
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.ndimage import median_filter
from analyze_indoor_study import analyze as indoor_run,aggregate as indoor_aggregate
ROOT=Path(__file__).resolve().parents[2]
METHODS=['mppi','mpc_d_cbf','frs_hard','frs_soft','frs_joint']

def static_geometry(world):
    scene=ET.parse(ROOT/f'experiments/benchmarks/static_barn/upstream/jackal_helper/worlds/BARN/world_{world}.world').find('world');out=[]
    for model in scene.findall('model'):
        cylinder=model.find('.//collision/geometry/cylinder')
        if cylinder is not None:out.append(list(map(float,model.findtext('pose').split()))[:2]+[float(cylinder.findtext('radius'))])
    return np.asarray(out)

def static_run(task,group):
    path=Path(task['source_result']);s=json.loads(path.read_text());a=np.atleast_1d(np.genfromtxt(path.with_suffix('.csv'),delimiter=',',names=True));ok=s['status']=='success';geometry=static_geometry(s['world']);gap=None
    if len(a) and len(geometry):gap=float((np.linalg.norm(np.c_[a['world_x'],a['world_y']][:,None,:]-geometry[None,:,:2],axis=2)-geometry[None,:,2]-.334).min())
    log=ROOT/f'experiments/benchmarks/static_barn/logs/{group}/{s["method"]}_{s["world"]}_{s["trial"]}_launch.log';ms=[float(z) for z in re.findall(r'WHEEL_PLAN_MS ([0-9.]+)',log.read_text())]
    return dict(**{**task,**s},success=ok,arrival_s=s['elapsed_sim_s'] if ok else None,total_arrival_s=s['goal_to_finish_s'] if ok else None,final_goal_distance_m=float(np.hypot(a['world_x'][-1]+2.25,a['world_y'][-1]-13.)) if len(a) else None,min_sampled_circle_clearance_m=gap,stopped_s=float(np.sum(np.r_[np.diff(a['sim_elapsed_s']),0.]*(abs(a['odom_vx'])<.03))) if len(a) else 0.,planning_mean_ms=float(np.mean(ms)) if ms else None)

def static_aggregate(rows):
    out=[]
    for method in ['mppi','slash']:
        for world in [None,0,6,12,18,36,54]:
            part=[r for r in rows if r['method']==method and (world is None or r['world']==world)];ok=[r for r in part if r['success']]
            avg=lambda key:float(np.mean([r[key] for r in ok])) if ok else None
            out.append(dict(method=method,world=world,runs=len(part),successes=len(ok),collisions=sum(r['status']=='collision' for r in part),timeouts=sum(r['status']=='timeout' for r in part),other_failures=sum(r['status'] not in ['success','collision','timeout'] for r in part),mean_success_arrival_s=avg('arrival_s'),mean_success_total_s=avg('total_arrival_s'),mean_success_path_m=avg('path_length_m'),min_sampled_circle_clearance_m=min((r['min_sampled_circle_clearance_m'] for r in part if r['min_sampled_circle_clearance_m'] is not None),default=None)))
    return out

def dynamic_analysis(tasks,out):
    source=ROOT/'experiments/benchmarks/dynamic_dynabarn/report.py';spec=importlib.util.spec_from_file_location('dynamic_study_report',source);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);rows=[];derived=out/'derived';derived.mkdir(exist_ok=True)
    for task in tasks:
        path=Path(task['source_result']);d=json.loads(path.read_text());r=module.run(path.parent,derived);r.update(source_result=str(path),raw_result_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),trial=task['trial'],joint_rollout_enabled=d['joint_rollout_enabled']);a=np.atleast_1d(np.genfromtxt(path.parent/'robot.csv',names=True,delimiter=','))
        r.update(truth_low_speed_s=0.,truth_longest_stationary_s=0.,truth_stationary_episodes_ge2s=0,stationary_before_contact=False)
        if len(a)>1:
            dt=np.diff(a['sim_elapsed_s']);v=np.hypot(np.diff(a['world_x']),np.diff(a['world_y']))/np.maximum(dt,1e-6);w=abs(np.diff(np.unwrap(a['yaw'])))/np.maximum(dt,1e-6);still=(median_filter(v,size=5)<.03)&(median_filter(w,size=5)<.05);spans=[];length=0.
            for flag,delta in zip(still,dt):
                if flag:length+=delta
                elif length:spans.append(length);length=0.
            if length:spans.append(length)
            r.update(truth_low_speed_s=float(dt[still].sum()),truth_longest_stationary_s=float(max(spans,default=0.)),truth_stationary_episodes_ge2s=sum(z>=2. for z in spans))
            if d['collision']:
                tail=a[a['sim_elapsed_s']>=a['sim_elapsed_s'][-1]-1.]
                if len(tail)>1:
                    delta=np.diff(tail['sim_elapsed_s']);speed=np.hypot(np.diff(tail['world_x']),np.diff(tail['world_y']))/np.maximum(delta,1e-6);omega=abs(np.diff(np.unwrap(tail['yaw'])))/np.maximum(delta,1e-6);r['stationary_before_contact']=bool(np.median(speed)<.03 and np.median(omega)<.05)
        rows.append(r)
    summary={}
    for method in METHODS:
        rr=[r for r in rows if r['method']==method];ok=[r for r in rr if r['success']];avg=lambda key:float(np.mean([x[key] for x in ok])) if ok else None
        summary[method]=dict(runs=len(rr),successes=len(ok),collisions=sum(x['collision'] for x in rr),timeouts=sum(x['status']=='timeout' for x in rr),other_failures=sum(not x['success'] and not x['collision'] and x['status']!='timeout' for x in rr),stationary_contacts=sum(x['stationary_before_contact'] for x in rr),mean_success_arrival_s=avg('arrival_s'),mean_success_total_goal_s=avg('total_goal_elapsed_s'),mean_success_path_m=avg('path_m'),mean_success_stationary_s=avg('truth_low_speed_s'))
    return dict(methods=METHODS,runs=rows,summary=summary)

def main():
    ap=argparse.ArgumentParser();ap.add_argument('study',type=Path);a=ap.parse_args();study=a.study;progress=json.loads((study/'progress.json').read_text());manifest=json.loads((study/'manifest.json').read_text());assert 'finished_utc' in progress and len(progress['completed'])==78
    out=study/'analysis';out.mkdir(exist_ok=True);tasks=progress['completed'];static=[static_run(t,manifest['group']) for t in tasks if t['kind']=='static'];dynamic=dynamic_analysis([t for t in tasks if t['kind']=='dynamic'],out);indoor=[indoor_run(t) for t in tasks if t['kind']=='indoor'];assert len(static)==24 and len(dynamic['runs'])==30 and len(indoor)==24
    documents={'static':dict(runs=static,summary=static_aggregate(static)),'dynamic':dynamic,'indoor':dict(planned=24,completed=24,runs=indoor,summary=indoor_aggregate(indoor))}
    for name,doc in documents.items():(out/f'{name}_results.json').write_text(json.dumps(doc,ensure_ascii=False,indent=2,default=lambda x:x.item())+'\n')
    print(json.dumps({k:d['summary'] for k,d in documents.items()},ensure_ascii=False,indent=2,default=lambda x:x.item()))
if __name__=='__main__':main()
