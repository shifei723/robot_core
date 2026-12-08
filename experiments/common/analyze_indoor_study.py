#!/usr/bin/env python3
from pathlib import Path
import gzip
import csv,json,re,sys,hashlib
import numpy as np
from scipy.optimize import linear_sum_assignment
CORE=Path(__file__).resolve().parents[2];R=CORE/'output/haven_unified_retest_20261208/formal'
sys.path.insert(0,str(CORE/'experiments/indoor_navigation'))
from indoor_scenario import actor_state
LABEL={'cv_hard':'CV-Hard','frs_hard':'FRS-Hard','soft_time':'Soft-Time','full':'HAVEN-Planner'}
def duration(t,mask):return float(np.sum(np.r_[np.diff(t),0.]*mask)) if len(t) else 0.
def episodes(t,mask):
 runs=[];length=0.
 for yes,step in zip(mask,np.r_[np.diff(t),0.]):
  if yes:length+=step
  elif length:runs.append(length);length=0.
 if length:runs.append(length)
 return max(runs,default=0.),sum(x>=10. for x in runs)
def latency(a):return dict(n=len(a),mean_ms=float(np.mean(a)),p95_ms=float(np.percentile(a,95))) if len(a) else None
def truth(s,time):
 out=[]
 for spec in s['multi_specs']:
  start=s['multi_onsets'].get(spec['id'],{}).get('t')
  motion=s.get('actor_motion',{});p,v=actor_state(spec,max(0.,time-start) if start is not None else 0.,motion.get('acceleration',.4),motion.get('corner_pause',.25))
  out.append((p,v))
 return out
def analyze(row):
 p=Path(row['source_result']);s=json.load(open(p));h=json.load(gzip.open(p.parent/'trace.json.gz','rt')) if (p.parent/'trace.json.gz').exists() else json.load(open(p.parent/'trace.json'));goal=s.get('goal_sent_at')
 if goal is None:return {**row,'status':'no_goal','success':False,'collision':s.get('collision',False),'arrival_s':None,'termination_s':s.get('duration')}
 a=[x for x in h['poses'] if x['t']>=goal];t=np.array([x['t']-goal for x in a]);v=np.abs([x['v'] for x in a]);states=np.array([x['status'] for x in a]);xy=np.array([x['pose'][:2] for x in a]);risk=np.isin(states,['DYNAMIC_WAIT','DYNAMIC_SHIELD','OBSERVING_UNKNOWN','DYNAMIC_SLOW'])&(v<.01)
 perception=np.isin(states,['WAIT_TRACK','WAIT_MAP','WAIT_STATIC_PRIOR','WAIT_ODOM']);stopped=v<.03
 status='infrastructure_error' if s.get('error') else 'collision' if s['collision'] else 'success' if s.get('combined_pass') else 'incomplete_height' if s.get('reached') else 'timeout'
 track_t=[];pairs=[];errors=[];pos_errors=[];prev={};frozen_checks=0
 for f in h['tracks']:
  exposed=f['t']-f['age'];gt=truth(s,exposed);obs=[o for o in f['objects'] if o['observed'] and o['state']==1];count=0
  if obs:
   cost=np.array([[np.linalg.norm(np.asarray(o['p'])-p) for p,vv in gt] for o in obs]);ii,jj=linear_sum_assignment(cost)
   for i,j in zip(ii,jj):
    if cost[i,j]<.6 and np.linalg.norm(gt[j][1])>.08:
     count+=1;errors.append(np.array(obs[i]['v'])-gt[j][1]);pos_errors.append(cost[i,j])
  track_t.append(f['t']-goal);pairs.append(count>=2)
  for o in f['objects']:
   if o['state']==3 and o['id'] in prev and prev[o['id']]['state']==3:
    for key in ['p','covariance','radius']:np.testing.assert_allclose(o[key],prev[o['id']][key],atol=1e-10)
    frozen_checks+=1
  prev={o['id']:o for o in f['objects']}
 true_count=[sum(np.linalg.norm(vv)>.08 for pp,vv in truth(s,x['t'])) for x in a]
 log=(p.parent/'haven_planner_node.log').read_text();plans=[float(x) for x in re.findall(r'WHEEL_PLAN_MS ([0-9.]+)',log)]
 dec=h['decisions'];overlap=sum(bool({u['id'] for u in d.get('unknown_regions',[])}&{x['id'] for x in d['tracks']}) for d in dec);assert overlap==0
 longest,nlong=episodes(t,risk);height=s.get('height_validation',{})
 dynamic_gap=min((float(np.linalg.norm(np.maximum(np.abs(np.array(q['pose'][:2])-np.array(o['p']))-np.array(o['half']),0.))-.43) for q in a for o in q['truth']),default=None)
 return {**row,'status':status,'success':status=='success','collision':s['collision'],'arrival_s':s['arrival_time']-goal if status=='success' else None,'termination_s':s['duration']-goal,'path_m':float(np.linalg.norm(np.diff(xy,axis=0),axis=1).sum()),'risk_wait_s':duration(t,risk),'perception_wait_s':duration(t,perception),'map_wait_s':duration(t,np.isin(states,['WAIT_MAP','WAIT_STATIC_PRIOR'])),'height_hold_s':duration(t,(states=='LOWERING')&(v<.01)),'turn_hold_s':duration(t,(states=='ALIGNING')&(v<.01)),'planning_idle_s':duration(t,np.isin(states,['IDLE','NO_PATH'])), 'waypoint_hold_s':duration(t,(states=='GOAL_REACHED')&(np.linalg.norm(xy-np.array(s['goal']),axis=1)>.3)),'stopped_s':duration(t,stopped),'longest_risk_wait_s':longest,'long_risk_wait_events':nlong,'min_clearance_m':s['min_clearance'],'min_dynamic_clearance_m':dynamic_gap,'min_beam_margin_m':height.get('min_beam_margin'),'min_leg_height_m':height.get('min_leg_height'),'final_leg_height_m':height.get('final_leg_height'),'final_goal_distance_m':float(np.linalg.norm(xy[-1]-s['goal'])),'max_true_moving':max(true_count,default=0),'true_pair_s':duration(t,np.array(true_count)>=2),'tracked_pair_s':duration(np.array(track_t),np.array(pairs)),'max_matched_dynamic':2 if any(pairs) else 1 if errors else 0,'velocity_rmse_mps':float(np.sqrt(np.mean(np.sum(np.square(errors),axis=1)))) if errors else None,'position_rmse_m':float(np.sqrt(np.mean(np.square(pos_errors)))) if pos_errors else None,'matched_samples':len(errors),'risk_seed_fallbacks':log.count('WHEEL_RISK_BUDGET'),'height_curve_fallbacks':log.count('WHEEL_HEIGHT_FALLBACK'),'local_segment_restarts':log.count('LOCAL_SEGMENT_FINISHED'),'planner_latency':latency(plans),'decision_latency':latency([d['decision_ms'] for d in dec if d.get('moving_track_count',0)>0 and not d['stale']]),'unknown_freeze_checks':frozen_checks,'unknown_motion_overlap':overlap,'controller_sha256':s['controller_sha256'],'planner_sha256':s['planner_sha256'],'simulator_sha256':s['simulator_sha256'],'scenario_sha256':s['scenario_sha256'],'goal_sent_at_s':goal}
def aggregate(rows):
 summary=[]
 for method in LABEL:
  part=[x for x in rows if x['method']==method];ok=[x for x in part if x['success']]
  if not part:continue
  def mean(key,subset):
   values=[x[key] for x in subset if x.get(key) is not None]
   return float(np.mean(values)) if values else None
  summary.append(dict(method=method,label=LABEL[method],runs=len(part),successes=len(ok),collisions=sum(x['collision'] for x in part),timeouts=sum(x['status']=='timeout' for x in part),other_failures=sum(x['status'] not in ['success','collision','timeout'] for x in part),mean_success_arrival_s=mean('arrival_s',ok),mean_success_path_m=mean('path_m',ok),mean_risk_wait_all_s=mean('risk_wait_s',part),mean_perception_wait_all_s=mean('perception_wait_s',part),mean_height_hold_all_s=mean('height_hold_s',part),mean_local_goal_hold_all_s=mean('waypoint_hold_s',part),mean_planning_idle_all_s=mean('planning_idle_s',part),mean_stopped_all_s=mean('stopped_s',part),min_clearance_m=min((x['min_clearance_m'] for x in part if x.get('min_clearance_m') is not None),default=None),min_beam_margin_m=min((x['min_beam_margin_m'] for x in part if x.get('min_beam_margin_m') is not None),default=None),max_long_risk_wait_s=max((x.get('longest_risk_wait_s',0) for x in part),default=0.),long_risk_events=sum(x.get('long_risk_wait_events',0) for x in part)))
 return summary
def main():
 global R
 import argparse
 ap=argparse.ArgumentParser();ap.add_argument('study',type=Path);R=ap.parse_args().study
 progress=json.load(open(R/'progress.json'));rows=[analyze(x) for x in progress['completed'] if x['kind']=='indoor'];summary=aggregate(rows)
 (R/'indoor_results.json').write_text(json.dumps(dict(planned=24,completed=len(rows),runs=rows,summary=summary),indent=2,ensure_ascii=False,default=lambda x:x.item()))
 fields=['method','speed','trial','status','arrival_s','termination_s','path_m','risk_wait_s','perception_wait_s','map_wait_s','height_hold_s','turn_hold_s','planning_idle_s','waypoint_hold_s','stopped_s','longest_risk_wait_s','long_risk_wait_events','min_clearance_m','min_dynamic_clearance_m','min_beam_margin_m','min_leg_height_m','final_leg_height_m','tracked_pair_s','true_pair_s','velocity_rmse_mps','risk_seed_fallbacks','height_curve_fallbacks','local_segment_restarts','source_result']
 with (R/'室内逐次结果.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.DictWriter(f,fields,extrasaction='ignore');w.writeheader();w.writerows(rows)
 if summary:
  with (R/'室内汇总.csv').open('w',encoding='utf-8-sig',newline='') as f:w=csv.DictWriter(f,summary[0].keys());w.writeheader();w.writerows(summary)
 print(json.dumps(summary,ensure_ascii=False,indent=2,default=lambda x:x.item()))
if __name__=='__main__':main()
