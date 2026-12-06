#!/usr/bin/env python3
"""Index existing artifacts without moving, replaying or reading bag payloads."""
import datetime,hashlib,json,os
from pathlib import Path
P=Path(__file__).resolve().parents[1];ROOT=P.parents[1];m=json.loads((P/'manifest.json').read_text());links=P/'links';links.mkdir(exist_ok=True)
def link(name,target):
 p=links/name
 if p.is_symlink():
  if p.resolve()==target.resolve():return
  raise RuntimeError('Existing link points elsewhere: '+str(p))
 if p.exists():raise RuntimeError('Refusing to replace existing path: '+str(p))
 p.symlink_to(os.path.relpath(target,p.parent),target_is_directory=target.is_dir())
def scan(path):
 out=[]
 if not path.exists():return out
 for root,dirs,files in os.walk(path):
  dirs[:]=[d for d in dirs if d not in {'build','install','log','.git','__pycache__','upstream','.deps','frames','rgb','derived_bag','raw_bag'}]
  for f in files:
   p=Path(root)/f
   if p.suffix in {'.py','.sh','.md','.csv','.gif','.png','.pdf'} or (p.suffix=='.json' and any(w in f for w in ['summary','audit','manifest'])):out.append(str(p.relative_to(ROOT)))
 return sorted(out)
link('recordings',ROOT/'data/perception_exp')
link('production_detector',ROOT/'perception/onboard_detector')
link('production_frs',ROOT/'navigation/HAVEN-Planner/src/planner/plan_manage')
records=[]
for i,g in enumerate(m['groups']):
 target=ROOT/g['path'];name='latest' if i==0 else g['role']+'_'+str(i)
 if target.exists():link(name,target)
 records.append({**g,'exists':target.exists(),'artifacts':scan(target)})
for scene,v in m['datasets'].items():
 target=ROOT/v['path']
 if target.exists():link('input_'+scene,target)
source_hashes={s:hashlib.sha256((ROOT/s).read_bytes()).hexdigest()for s in m['production_sources'] if (ROOT/s).is_file()}
summary={scene:json.loads((ROOT/m['latest_result']/scene/'report/summary.json').read_text())for scene in m['datasets']if(ROOT/m['latest_result']/scene/'report/summary.json').exists()}
(P/'results').mkdir(exist_ok=True)
(P/'results/latest_summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
inventory={'generated':datetime.datetime.now().astimezone().isoformat(),'root':str(ROOT),'groups':records,'other_output_directories':sorted(p.name for p in (ROOT/'output').iterdir()if p.is_dir() and str(p.relative_to(ROOT)) not in {g['path']for g in m['groups']}),'production_source_sha256':source_hashes,'other_perception_recordings':sorted(p.name for p in (ROOT/'data/perception_exp').iterdir()if p.is_dir())}
(P/'inventory.json').write_text(json.dumps(inventory,ensure_ascii=False,indent=2)+'\n')
print('已生成 inventory.json、results/latest_summary.json 和 links/；未修改原始数据或结果')
