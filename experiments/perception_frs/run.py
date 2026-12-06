#!/usr/bin/env python3
"""Unified entry point. List/check are read-only; replay always uses a fresh run."""
import argparse,datetime,fcntl,hashlib,importlib.util,json,os,shutil,subprocess,sys,platform
from pathlib import Path
PACKAGE=Path(__file__).resolve().parent
ROOT=PACKAGE.parents[1]
RAW=PACKAGE/'scripts/raw_sensor'
MANIFEST=json.loads((PACKAGE/'manifest.json').read_text())
def main():
 ap=argparse.ArgumentParser(description=__doc__)
 ap.add_argument('action',choices=['list','check','catalog','build','redraw','replay','validate'])
 ap.add_argument('--output',type=Path,help='Replay: a NEW directory; redraw: existing experiment directory')
 ap.add_argument('--datasets',type=Path,help='JSON with datasets: {S1: {path, display_crop_s}, ...}')
 ap.add_argument('--rate',type=float,default=.2)
 ap.add_argument('--domain-first',type=int,default=96);ap.add_argument('--domain-second',type=int,default=97)
 a=ap.parse_args()
 if not 0<a.rate<=1:ap.error('rate must be in (0,1]')
 if a.domain_first==a.domain_second or not all(1<=d<=232 for d in [a.domain_first,a.domain_second]):ap.error('Use distinct ROS domains in 1..232, separate from live nodes')
 config=json.loads(a.datasets.read_text()) if a.datasets else MANIFEST
 if not config.get('datasets'):ap.error('No datasets configured')
 for scene,meta in config['datasets'].items():
  if not scene or Path(scene).name!=scene or scene in ('.','..'):ap.error('Scene names must be single directory names')
  if not isinstance(meta.get('display_crop_s'),list) or len(meta['display_crop_s'])!=2 or not 0<=meta['display_crop_s'][0]<meta['display_crop_s'][1]:ap.error('Each scene requires an increasing display_crop_s pair')
 def call(cmd,**kwargs):subprocess.run(list(map(str,cmd)),check=True,**kwargs)
 if a.action=='list':
  print('数据:');print(json.dumps(config['datasets'],ensure_ascii=False,indent=2))
  for g in MANIFEST['groups']:print(f"[{g['role']}] {g['path']}\n  {g['note']}")
  return
 if a.action=='catalog':call([sys.executable,PACKAGE/'scripts/catalog.py']);return
 env=os.environ.copy();env.update(PERCEPTION_ROOT=str(ROOT),PERCEPTION_RATE=str(a.rate),PERCEPTION_DOMAIN_FIRST=str(a.domain_first),PERCEPTION_DOMAIN_SECOND=str(a.domain_second))
 if a.datasets:env['PERCEPTION_DATASETS']=str(a.datasets.resolve())
 output=(a.output or ROOT/MANIFEST['latest_result']).resolve();env['PERCEPTION_OUTPUT']=str(output)
 if a.action=='check':
  missing=[]
  for scene,v in config['datasets'].items():
   base=ROOT/v['path']
   for rel in ['raw_bag/metadata.yaml','config_snapshot/vins.yaml','config_snapshot/left.yaml','config_snapshot/right.yaml','config_snapshot/detector.yaml','config_snapshot/calibration.json']:
    if not(base/rel).is_file():missing.append(str(base/rel))
   print(scene,base,'SQLite parts:',len(list((base/'raw_bag').glob('*.db3'))))
   if len(list((base/'raw_bag').glob('*.db3')))!=1:missing.append(f'{scene}: raw adapter requires one .db3')
  for module in ['numpy','yaml','cv2','rclpy','rosbag2_py','scipy','matplotlib','PIL','haven_planner_msgs']:
   found=importlib.util.find_spec(module) is not None;print('module',module,'OK' if found else 'MISSING')
   if not found:missing.append(module)
  for rel in ['install/ws_perception/vins/lib/vins/vins_node','install/ws_perception/onboard_detector/lib/onboard_detector/detector_node','install/rtabmap/rtabmap_slam/lib/rtabmap_slam/rtabmap','scripts/config/fastdds_navigation_udp.xml']:
   found=(ROOT/rel).is_file();print(rel,'OK' if found else 'MISSING')
   if not found:missing.append(rel)
  if not shutil.which('ros2'):missing.append('ros2 CLI')
  print('检查通过' if not missing else '缺失: '+', '.join(missing));sys.exit(bool(missing))
 if a.action=='replay':
  if a.output is None:ap.error('replay requires --output pointing to a NEW directory')
  protected=[(ROOT/v['path']).resolve()for v in config['datasets'].values()]+[(ROOT/g['path']).resolve()for g in MANIFEST['groups']]
  if any(output==p or output in p.parents or p in output.parents for p in protected):ap.error('Output overlaps preserved data/results')
  if output.exists():ap.error('Replay output already exists; use a NEW directory')
 if a.action=='redraw' and not output.is_dir():ap.error('Result directory does not exist')
 lock=(PACKAGE/'.run.lock').open('w')
 try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 except BlockingIOError:ap.error('Another managed experiment is running')
 assets=PACKAGE/'assets';assets.mkdir(exist_ok=True)
 if a.action in ['build','redraw','replay','validate']:
  # Compile for the local architecture; never reuse the other host's binary.
  call(['g++','-std=c++17','-O2','-I'+str(RAW/'code/include'),'-I/usr/include/eigen3',RAW/'code/evaluate_frs_query.cpp','-o',assets/'evaluate_frs_query'])
  fonts=ROOT/MANIFEST['latest_result']/'fonts'
  for file in fonts.glob('*.ttf'):
   if not(assets/'fonts'/file.name).exists():(assets/'fonts').mkdir(exist_ok=True);shutil.copy2(file,assets/'fonts'/file.name)
 if a.action=='build':return
 if a.action=='validate':
  cmd=[sys.executable,PACKAGE/'scripts/validate_saved_results.py']
  if a.output:cmd+=['--output',a.output]
  call(cmd,env=env);return
 if a.action=='replay':
  if a.output is None:ap.error('replay requires --output pointing to a NEW directory')
  # Never place regenerated runs inside or above a preserved recording/result.
  protected=[(ROOT/v['path']).resolve()for v in config['datasets'].values()]+[(ROOT/g['path']).resolve()for g in MANIFEST['groups']]
  if any(output==p or output in p.parents or p in output.parents for p in protected):ap.error('Output overlaps a preserved input/result; choose output/perception_frs_runs/<new-name>')
  output.mkdir(parents=True,exist_ok=False)
  provenance={'created':datetime.datetime.now().astimezone().isoformat(),'root':str(ROOT),'datasets':config['datasets'],'rate':a.rate,'domains':[a.domain_first,a.domain_second],'offline_quality_only':True,'source_sha256':{str(p.relative_to(PACKAGE)):hashlib.sha256(p.read_bytes()).hexdigest()for p in RAW.rglob('*')if p.is_file() and '__pycache__' not in p.parts},'git_status':subprocess.check_output(['git','status','--short'],cwd=ROOT,text=True)}
  provenance.update(git_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),python=sys.version,ros_distro=os.environ.get('ROS_DISTRO'),architecture=platform.machine(),production_source_sha256={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest()for p in MANIFEST['production_sources']if(ROOT/p).is_file()})
  (output/'run_manifest.json').write_text(json.dumps(provenance,ensure_ascii=False,indent=2))
  shutil.copy2(a.datasets or PACKAGE/'manifest.json',output/'datasets_used.json');env['PERCEPTION_DATASETS']=str(output/'datasets_used.json')
  for step in ['firstpass.py','prepare_derived.py','secondpass.py']:
   print('运行',step,flush=True)
   with (output/(step+'.log')).open('w') as log:call([sys.executable,RAW/step],env=env,stdout=log,stderr=subprocess.STDOUT)
 if a.action in ['redraw','replay','validate']:
  if not output.is_dir():ap.error('Result directory does not exist')
  if a.datasets is None and (output/'datasets_used.json').is_file():env['PERCEPTION_DATASETS']=str(output/'datasets_used.json')
  call([sys.executable,RAW/'render_results.py'],env=env)
  print('结果:',output)
if __name__=='__main__':main()
