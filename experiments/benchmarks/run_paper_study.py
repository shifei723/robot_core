#!/usr/bin/env python3
"""Serial, source-frozen HAVEN study. Every scheduled trial and failure is retained."""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tarfile
import time

ROOT=Path(__file__).resolve().parents[2]
IMAGE='barn-jazzy-mpc-d-cbf:local'
INDOOR={'cv_hard':('cv','hard',0.),'frs_hard':('frs','hard',0.),'soft_time':('frs','soft',0.),'full':('frs','soft',.5)}

def source_files():
    for directory in [ROOT/'navigation/HAVEN-Planner',ROOT/'experiments']:
        for folder,dirs,files in os.walk(directory):
            dirs[:]=[d for d in dirs if d not in ('.workspaces','reference_results','results','logs','__pycache__','.pytest_cache','derived','reports','assets','links')]
            for name in files:
                p=Path(folder)/name
                if p.suffix in ('.py','.cpp','.hpp','.h','.sh','.xml','.yaml','.json','.world','.sdf','.urdf','.xacro','.config','.npy') or p.name=='CMakeLists.txt':
                    if p.is_file() and not p.is_symlink():yield p

def binary_hashes():
    paths=[]
    for prefix in ['experiments/benchmarks/.workspaces/jazzy_haven/install/haven_planner','install/sensor_navigation/haven_planner']:
        for executable in ['haven_planner_node','closed_loop_controller']:
            p=ROOT/prefix/'lib/haven_planner'/executable
            if not p.is_file():raise RuntimeError(f'Missing canonical executable: {p}')
            paths.append(p)
    return {str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}

def hashes():return {str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(source_files())}

def tasks(pilot):
    if pilot:
        return [dict(kind='static',method=m,world=0,trial=0) for m in ('slash','mppi')]+[dict(kind='dynamic',method=m,phase=0,trial=0) for m in ('frs_joint','mppi','mpc_d_cbf')]+[dict(kind='indoor',method='full',speed=.22,trial=0)]
    out=[]
    for i,w in enumerate([0,6,12,18,36,54]):
        for trial in range(2):
            methods=['mppi','slash'];methods=methods if (i+trial)%2==0 else methods[::-1]
            out += [dict(kind='static',method=m,world=w,trial=trial) for m in methods]
    for i,phase in enumerate([0,7,14]):
        for trial in range(2):
            methods=['mppi','mpc_d_cbf','frs_hard','frs_soft','frs_joint'];methods=methods[i:]+methods[:i]
            if trial:methods.reverse()
            out += [dict(kind='dynamic',method=m,phase=phase,trial=trial) for m in methods]
    for i,speed in enumerate([.18,.22,.26]):
        for trial in range(2):
            methods=list(INDOOR);methods=methods[i:]+methods[:i]
            if trial:methods.reverse()
            out += [dict(kind='indoor',method=m,speed=speed,trial=trial) for m in methods]
    return out

def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--output',type=Path,required=True);ap.add_argument('--pilot',action='store_true');ap.add_argument('--group',help='New result cohort name; never overwrite older pilots');ap.add_argument('--resume',action='store_true');a=ap.parse_args()
    out=a.output.resolve();out.mkdir(parents=True,exist_ok=True);logdir=out/'logs';logdir.mkdir(exist_ok=True)
    group=a.group or 'haven_20261208_'+('pilot' if a.pilot else 'formal')
    if not group.replace('_','').replace('-','').isalnum():raise ValueError('Invalid group name')
    plan=tasks(a.pilot);frozen=hashes();manifest_path=out/'manifest.json'
    if manifest_path.exists():
        if not a.resume:raise RuntimeError('Study exists: use a new directory or explicit --resume')
        manifest=json.loads(manifest_path.read_text());assert frozen==manifest['source_sha256'],'Sources changed since study freeze';assert manifest['tasks']==plan
        progress=json.loads((out/'progress.json').read_text())
    else:
        manifest=dict(created_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),git_head=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),source_sha256=frozen,tasks=plan,group=group,image=IMAGE,image_id=subprocess.check_output(['docker','image','inspect',IMAGE,'--format','{{.Id}}'],text=True).strip(),binary_sha256=binary_hashes(),scope='Fresh matched static BARN, DynaBARN and indoor trials using canonical HAVEN-Planner. No truth fed to navigation. Pilot excluded from formal statistics.',minimum_indoor_leg_height_m=.14,benchmark_workspace='.workspaces/jazzy_haven')
        manifest_path.write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
        with tarfile.open(out/'source_snapshot.tar.gz','w:gz') as tf:
            for p in source_files():tf.add(p,arcname=str(p.relative_to(ROOT)))
        progress=dict(planned=len(plan),completed=[],started_utc=datetime.datetime.now(datetime.timezone.utc).isoformat())
    for i,t in enumerate(plan):
        if i<len(progress['completed']):assert {k:progress['completed'][i][k] for k in t}==t;continue
        assert hashes()==manifest['source_sha256'],'Source changed during study'
        assert binary_hashes()==manifest['binary_sha256'],'Executable changed during study'
        assert subprocess.check_output(['docker','image','inspect',IMAGE,'--format','{{.Id}}'],text=True).strip()==manifest['image_id']
        env=os.environ.copy();env['BENCH_IMAGE']=IMAGE;env.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
        if t['kind']=='static':
            env.update(BARN_RUN_SET=group,BARN_GOAL_TOLERANCE='1.0')
            cmd=[str(ROOT/'experiments/benchmarks/static_barn/run.sh'),t['method'],str(t['world']),str(t['trial'])]
            result=ROOT/f'experiments/benchmarks/static_barn/results/{group}/{t["method"]}_world_{t["world"]}_trial_{t["trial"]}.json'
        elif t['kind']=='dynamic':
            env.update(DYNA_GROUP=group,DYNA_PROTOCOL='challenge',DYNA_LOCALIZATION='velocity_imu',DYNA_ACTIVE_ESCAPE='false',DYNA_LOCAL_PLANNER='false',DYNA_JOINT_ROLLOUT='false')
            cmd=[str(ROOT/'experiments/benchmarks/dynamic_dynabarn/run.sh'),t['method'],str(t['phase']),str(t['trial'])]
            result=ROOT/f'experiments/benchmarks/dynamic_dynabarn/results/{group}/{t["method"]}_phase_{t["phase"]}_trial_{t["trial"]}/result.json'
        else:
            prediction,timing,spatial=INDOOR[t['method']];run=out/'indoor'/f'{t["method"]}_v{t["speed"]:.2f}_r{t["trial"]}'
            result=run/'summary.json';container='robot-core-paper-indoor-'+('pilot' if a.pilot else 'formal')+f'-{i}'
            script='cd /repo; source experiments/sensor_navigation/env.sh; exec python3 experiments/common/validate_geometric_pipeline.py "$@"'
            options=['--case','indoor_turn_height','--indoor-scenario','dual_crossing','--beam-clearance','.60','--minimum-leg-height','.14','--goal-height-tolerance','.008','--search-budget','.1','--search-heuristic','1.8','--camera-focal','170','--record-period','.05','--compress-trace','--static-prior','--timing-policy',timing,'--prediction',prediction,'--spatial-weight',str(spatial),'--frs-weight','2','--encounter-speed',str(t['speed']),'--coast-timeout','1','--duration','180','--height-spatial-tracking','--robot-speed','.5','--robot-yaw-rate','1','--robot-acceleration','.5','--robot-braking','.5','--domain','176','--output','/repo/'+str(run.relative_to(ROOT))]
            cmd=['docker','run','--rm','--network','host','--ipc','private','--shm-size','1g','--name',container,'-v',str(ROOT)+':/repo','-v',str(ROOT.parent/'slash_robot_control')+':/slash_reference:ro','robot-core-sensor-navigation-dynamics:jazzy','bash','-c',script,'bash',*options]
        if result.exists():raise RuntimeError(f'Refusing to overwrite unrecorded result: {result}')
        log=logdir/f'{i+1:02d}_{t["kind"]}_{t["method"]}.log';progress['active']=dict(**t,number=i+1,command=cmd,started_utc=datetime.datetime.now(datetime.timezone.utc).isoformat());(out/'progress.json').write_text(json.dumps(progress,indent=2))
        print('START',i+1,len(plan),t,flush=True);begin=time.monotonic()
        with log.open('w') as f:code=subprocess.call(cmd,env=env,cwd=ROOT,stdout=f,stderr=subprocess.STDOUT)
        s=json.loads(result.read_text()) if result.exists() else {}
        status=s.get('status') if t['kind']!='indoor' else 'infrastructure_error' if s.get('error') else 'collision' if s.get('collision') else 'success' if s.get('combined_pass') else 'incomplete_height' if s.get('reached') else 'timeout'
        if not s or code!=0:status='infrastructure_error'
        row=dict(**t,status=status,exit_code=code,wall_s=time.monotonic()-begin,source_result=str(result),log=str(log),command=cmd)
        progress['completed'].append(row);progress.pop('active',None);(out/'progress.json').write_text(json.dumps(progress,ensure_ascii=False,indent=2)+'\n');print('END',i+1,status,flush=True)
        if status=='infrastructure_error':raise RuntimeError('Infrastructure error: fix before continuing; failure retained in progress')
    progress['finished_utc']=datetime.datetime.now(datetime.timezone.utc).isoformat();(out/'progress.json').write_text(json.dumps(progress,ensure_ascii=False,indent=2)+'\n')
if __name__=='__main__':main()
