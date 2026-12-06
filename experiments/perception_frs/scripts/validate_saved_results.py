#!/usr/bin/env python3
"""Regenerate saved-data conversion/rendering in a fresh directory and verify."""
import argparse,datetime,os,subprocess,json
from pathlib import Path
from verify_saved_outputs import verify
pkg=Path(__file__).resolve().parents[1];root=pkg.parents[1]
ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--output',type=Path);args=ap.parse_args()
source=root/'output/raw_sensor_eval_20261204'
out=(args.output or root/('output/perception_frs_validation_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))).resolve()
protected=[source.resolve()]+[(root/v['path']).resolve()for v in json.loads((pkg/'manifest.json').read_text())['datasets'].values()]
if any(out==p or out in p.parents or p in out.parents for p in protected):ap.error('Validation output overlaps preserved inputs/results')
out.mkdir(parents=True,exist_ok=False)
for scene in ['S1','S2']:
 p=out/scene;p.mkdir();(p/'firstpass').symlink_to(source/scene/'firstpass');(p/'secondpass').symlink_to(source/scene/'secondpass')
env=os.environ.copy();env.update(PERCEPTION_OUTPUT=str(out))
env.pop('PERCEPTION_DATASETS',None) # This regression check always targets preserved latest S1/S2.
for name in ['prepare_derived.py','render_results.py']:subprocess.run(['/usr/bin/python3',str(pkg/'scripts/raw_sensor'/name)],env=env,check=True)
verify(out)
