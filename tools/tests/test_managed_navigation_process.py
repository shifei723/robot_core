"""Process ownership regression: unrelated groups survive a navigation stop."""
import importlib.util,subprocess,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location('managed',ROOT/'tools/managed_navigation_process.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)

def test_stop_only_terminates_registered_group_and_descendants(tmp_path):
 unrelated=subprocess.Popen([sys.executable,'-c','import time;time.sleep(30)'],start_new_session=True)
 parent=subprocess.Popen([sys.executable,str(ROOT/'tools/managed_navigation_process.py'),'start',str(tmp_path),'--',sys.executable,'-c',
  'import subprocess,sys,time; subprocess.Popen([sys.executable,"-c","import time;time.sleep(30)"],start_new_session=True);time.sleep(30)'])
 try:
  end=time.monotonic()+2
  while not m.owned(tmp_path) and time.monotonic()<end:time.sleep(.02)
  records=m.owned(tmp_path);assert records
  time.sleep(.1);m.stop(tmp_path);parent.wait(timeout=3)
  assert unrelated.poll() is None
  assert all(not m.current(record) for record in records)
  assert not m.owned(tmp_path)
 finally:
  unrelated.terminate();unrelated.wait(timeout=3)
  if parent.poll() is None:parent.terminate();parent.wait(timeout=3)
