#!/usr/bin/env python3
"""Verify conversion/rendering against the preserved latest run, read-only inputs."""
import argparse,csv,datetime,json,math,subprocess,sys
from pathlib import Path
from PIL import Image
P=Path(__file__).resolve().parents[1];ROOT=P.parents[1]
def verify(out):
 source=ROOT/'output/raw_sensor_eval_20261204';out=Path(out).resolve()
 if out==source.resolve():raise ValueError('Expected independently regenerated results')
 maximum=0.
 for scene,frames in [('S1',49),('S2',41)]:
  for rel in ['poses_base.json','input_audit.json','report/summary.json']:
   assert json.loads((out/scene/rel).read_text())==json.loads((source/scene/rel).read_text()),(scene,rel)
  with (out/scene/'report/frs_predictions.csv').open() as f:actual=list(csv.DictReader(f))
  with (source/scene/'report/frs_predictions.csv').open() as f:expected=list(csv.DictReader(f))
  assert len(actual)==len(expected),scene
  for x,y in zip(actual,expected):
   for key in x:
    if key=='id':assert x[key]==y[key]
    else:
     delta=abs(float(x[key])-float(y[key]));maximum=max(maximum,delta)
     assert delta<=(1e-6 if key in ('time','query_time')else 1e-9),(scene,key,delta)
  im=Image.open(out/scene/'report'/f'{scene}_rgb_cloud_frs.gif');assert im.n_frames==frames
  image=Image.open(out/scene/'report'/f'{scene}_keyframes.png');assert all(abs(v-300)<1 for v in image.info['dpi'])
  assert (out/scene/'report'/f'{scene}_keyframes.pdf').stat().st_size>0
 result=subprocess.run([sys.executable,str(P/'run.py'),'replay','--output',str(source)],capture_output=True,text=True)
 assert result.returncode!=0 and 'overlaps' in result.stderr,result.stderr
 record=dict(time=datetime.datetime.now().astimezone().isoformat(),passed=True,checks=['both converted poses and input audits equal to originals','both rendering summaries equal to originals','production FRS numerical agreement','GIF frame counts 49/41','PNG 300 DPI and PDF present','replay rejects preserved original output'],maximum_frs_numeric_difference=maximum,scope='Organization-only saved-data conversion and rendering; VINS/detector not rerun.',output=str(out))
 (out/'validation.json').write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n');print(json.dumps(record,ensure_ascii=False))
 return record
if __name__=='__main__':
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('output',type=Path);a=ap.parse_args();verify(a.output)
