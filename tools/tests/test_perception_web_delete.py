"""Filesystem and HTTP deletion contracts; runs without ROS using the real methods.
All deletion fixtures are confined to TemporaryDirectory, never recorded data.
"""
import ast,json,logging,hashlib,os,shutil,signal,tempfile,threading,time,unittest,uuid,csv,datetime,re,subprocess
from pathlib import Path
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from urllib.parse import urlparse,parse_qs
from urllib.request import Request,urlopen
from urllib.error import HTTPError
from unittest import mock
source=Path(os.environ.get('PERCEPTION_LOGGER_SOURCE',str(Path(__file__).resolve().parents[1]/'perception_eval_logger.py')))
tree=ast.parse(source.read_text());definition=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='PerceptionEvalLogger')
ns=dict(hashlib=hashlib,csv=csv,datetime=datetime,re=re,subprocess=subprocess,os=os,shutil=shutil,uuid=uuid,time=time,signal=signal,json=json,BaseHTTPRequestHandler=BaseHTTPRequestHandler,urlparse=urlparse,parse_qs=parse_qs)
# Load the actual pure profile helpers when present, without importing ROS.
for n in tree.body:
 if isinstance(n,ast.Assign):
  for target in n.targets:
   if isinstance(target,ast.Name) and target.id in ['BAG_TOPICS','CAPTURE_BAG_TOPICS','LIGHT_BAG_TOPICS','DENSE_OUTPUT_TOPICS','RECORD_PROFILE_LABELS','FRAME_HEADER','SYS_HEADER']:
    ns[target.id]=ast.literal_eval(n.value)
for n in tree.body:
 if isinstance(n,ast.FunctionDef) and n.name in ['recording_topics','recording_scope','save_recording_configs','bag_record_command','_sanitize_name']:
  exec(compile(ast.Module(body=[n],type_ignores=[]),str(source),'exec'),ns)
methods=[n for n in definition.body if isinstance(n,ast.FunctionDef) and n.name in ['delete_experiment','get_status','stop_recording','start_recording','rename_experiment']]
for method in methods:exec(compile(ast.Module(body=[method],type_ignores=[]),str(source),'exec'),ns)
class Logger:
 get_logger=lambda self:logging.getLogger('web_delete_test')
for method in methods:setattr(Logger,method.name,ns[method.name])
ns['PerceptionEvalLogger']=Logger
html=next(n.value for n in tree.body if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='HTML_PAGE' for t in n.targets));ns['HTML_PAGE']=ast.literal_eval(html)
handler=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='make_handler');exec(compile(ast.Module(body=[handler],type_ignores=[]),str(source),'exec'),ns)
class Tests(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name)/'experiments';self.root.mkdir();self.n=Logger();self.n.out_root=str(self.root);self.n._lock=threading.Lock();self.n._finalizing_dirs=set();self.n.recording=False;self.n.active_dir='';self.n.start_wall=0;self.n.exp_name='test';self.n.record_bag=False;self.n.frame_rows=self.n.sys_rows=0;self.n._latest_status={};self.n._frames_fp=self.n._sys_fp=self.n._bag_proc=None
 def tearDown(self):self.tmp.cleanup()
 def exp(self,name):
  p=self.root/name;p.mkdir();(p/'frames.csv').write_text('header\n');(p/'raw_bag').mkdir();(p/'raw_bag'/'test.db3').write_bytes(b'fixture');return p
 def test_delete_entire_experiment_only(self):
  p=self.exp('S1_真实行走');other=self.exp('S2');self.assertTrue(self.n.delete_experiment(p.name)['ok']);self.assertFalse(p.exists());self.assertTrue(other.exists());self.assertFalse(any(self.root.glob('.deleting-*')))
 def test_recording_and_finalization_rejected(self):
  p=self.exp('S1');self.n.active_dir=str(p);self.n.recording=True;self.assertFalse(self.n.delete_experiment('S1')['ok']);self.assertFalse(self.n.get_status()['experiments'][0]['deletable']);self.n.recording=False;self.n._finalizing_dirs.add('S1');self.assertFalse(self.n.delete_experiment('S1')['ok']);self.assertTrue(p.exists())
 def test_invalid_paths_and_symlinks(self):
  outside=Path(self.tmp.name)/'outside';outside.mkdir();(outside/'frames.csv').write_text('keep');(self.root/'linked').symlink_to(outside,target_is_directory=True)
  for name in ['', '.', '..', '../outside', str(outside), 'bad/name','bad\\name','x\0y','linked']:
   self.assertFalse(self.n.delete_experiment(name)['ok'],repr(name))
  self.assertTrue((outside/'frames.csv').exists());self.assertTrue(self.root.exists());self.assertEqual(self.n.get_status()['experiments'],[])
 def test_rename_cannot_bypass_active_guard(self):
  p=self.exp('S1');self.n.recording=True;self.n.active_dir=str(p)
  self.assertFalse(self.n.rename_experiment('../S1','new')['ok']);self.assertFalse(self.n.rename_experiment('S1','new')['ok']);self.assertTrue(p.exists())
 def test_unlisted_directory_rejected(self):
  p=self.root/'reports';p.mkdir();(p/'figure.pdf').write_bytes(b'keep');self.assertFalse(self.n.delete_experiment('reports')['ok']);self.assertTrue(p.exists())
 def test_filesystem_error_preserves_remaining_data(self):
  p=self.exp('S1')
  with mock.patch.object(shutil,'rmtree',side_effect=PermissionError('fixture')):self.assertFalse(self.n.delete_experiment('S1')['ok'])
  self.assertTrue((p/'raw_bag'/'test.db3').exists())
 def test_stop_recording_race(self):
  p=self.exp('S1');entered=threading.Event();release=threading.Event()
  class Bag:
   pid=999999;done=False
   def poll(self):return 0 if self.done else None
   def wait(self,timeout):entered.set();release.wait(2);self.done=True;return 0
  self.n.recording=True;self.n.active_dir=str(p);self.n._bag_proc=Bag();result=[]
  with mock.patch.object(os,'killpg'),mock.patch.object(os,'getpgid',return_value=999999):
   t=threading.Thread(target=lambda:result.append(self.n.stop_recording()));t.start()
   try:
    self.assertTrue(entered.wait(1));self.assertFalse(self.n.delete_experiment('S1')['ok']);self.assertFalse(self.n.start_recording('new')['ok']);self.assertTrue(p.exists())
   finally:release.set();t.join(3)
  self.assertTrue(result[0]['ok']);self.assertTrue(self.n.delete_experiment('S1')['ok'])
 def test_http_confirmation_origin_and_json(self):
  p=self.exp('S1');server=ThreadingHTTPServer(('127.0.0.1',0),ns['make_handler'](self.n));thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start();base=f'http://127.0.0.1:{server.server_port}'
  def send(payload,content='application/json',origin=None):
   headers={'Content-Type':content}
   if origin:headers['Origin']=origin
   req=Request(base+'/api/delete',data=json.dumps(payload).encode(),headers=headers,method='POST')
   try:
    with urlopen(req,timeout=3) as r:return r.status,json.load(r)
   except HTTPError as e:return e.code,json.load(e)
  try:
   self.assertEqual(send({'folder':'S1','confirm':'wrong'})[0],400);self.assertTrue(p.exists())
   self.assertEqual(send({'folder':'S1','confirm':'S1'},origin='https://other.invalid')[0],403);self.assertTrue(p.exists())
   self.assertEqual(send({'folder':'S1','confirm':'S1'},content='text/plain')[0],400);self.assertTrue(p.exists())
   code,res=send({'folder':'S1','confirm':'S1'},origin=base);self.assertEqual(code,200);self.assertTrue(res['ok']);self.assertFalse(p.exists())
   with urlopen(base,timeout=3) as r:self.assertIn('deleteExp',r.read().decode())
  finally:server.shutdown();server.server_close();thread.join(2)
if __name__=='__main__':unittest.main(verbosity=2)
