import json,unittest
from pathlib import Path
from unittest import mock
import test_perception_web_delete as base
class Profiles(unittest.TestCase):
 setUp=base.Tests.setUp
 tearDown=base.Tests.tearDown
 def test_light_excludes_large_streams_and_keeps_motion(self):
  topics=base.ns['recording_topics']('light')
  self.assertFalse(any(t.endswith('/image_raw') for t in topics))
  self.assertFalse(any(t in topics for t in base.ns['DENSE_OUTPUT_TOPICS']))
  for t in ['/imu_propagate','/odometry_imu_base','/dynamic_obstacles/tracks','/detection/semantic_boxes','/tf','/tf_static','/onboard_detector/timing/events']:self.assertIn(t,topics)
  topics.append('fixture');self.assertNotIn('fixture',base.ns['recording_topics']('light'))
 def test_rgbd_replay_inputs_preserved(self):
  topics=base.ns['recording_topics']('rgbd')
  for t in ['/camera/color/image_raw','/camera/depth/image_raw','/camera/color/camera_info','/camera/depth/camera_info','/imu_propagate','/odometry_imu_base','/cloud_ground','/detection/semantic_boxes','/tf_static']:self.assertIn(t,topics)
  self.assertFalse(any(t in topics for t in base.ns['DENSE_OUTPUT_TOPICS']))
 def test_capture_has_all_camera_inputs_without_algorithm_outputs(self):
  topics=base.ns['recording_topics']('capture')
  for t in ['/camera/color/image_raw','/camera/depth/image_raw','/camera/left_ir/image_raw','/camera/right_ir/image_raw','/camera/gyro_accel/sample','/tf_static']:self.assertIn(t,topics)
  self.assertFalse(any(t.startswith('/odometry') or t.startswith('/onboard_detector') or t.startswith('/dynamic_obstacles') for t in topics))
  self.assertEqual(base.ns['recording_scope']('capture',True),'raw_sensor_inputs')
 def test_snapshot_exact_calibration_and_missing_files(self):
  source=self.root/'source';target=self.root/'capture';target.mkdir();cfg=source/'perception/visual_dynamic_perception/runtime/336l';cfg.mkdir(parents=True);(cfg/'vins.yaml').write_text('test calibration')
  with mock.patch.dict(base.ns['os'].environ,{'ROBOT_CORE':str(source)}):result=base.ns['save_recording_configs'](str(target))
  self.assertEqual((target/'config_snapshot/vins.yaml').read_text(),'test calibration');self.assertEqual(len(result['saved']),1);self.assertIn('left.yaml',result['missing'])
 def test_original_full_profile_retained(self):self.assertEqual(base.ns['recording_topics']('full'),base.ns['BAG_TOPICS'])
 def test_invalid_profile_does_not_create_data(self):
  result=self.n.start_recording('fixture',True,profile='unknown');self.assertFalse(result['ok']);self.assertEqual(list(self.root.iterdir()),[])
 def test_manifest_and_low_priority_command(self):
  with mock.patch.object(base.ns['subprocess'],'Popen') as start:
   start.return_value.poll.return_value=0
   try:
    result=self.n.start_recording('fixture',True,profile='light');self.assertTrue(result['ok'])
    cmd=start.call_args.args[0];self.assertEqual(cmd[:6],['nice','-n','5','ros2','bag','record'])
    manifest=json.loads((Path(self.n.active_dir)/'capture_manifest.json').read_text());self.assertEqual(manifest['record_profile'],'light');self.assertFalse(manifest['has_rgbd_inputs']);self.assertEqual(manifest['replay_scope'],'tracks_and_frs');self.assertEqual(cmd[8:],manifest['requested_topics'])
   finally:
    if self.n.recording:self.n.stop_recording()
 def test_csv_only_scope(self):
  try:
   result=self.n.start_recording('fixture',False,profile='rgbd');self.assertTrue(result['ok']);self.assertEqual(result['replay_scope'],'csv_only');manifest=json.loads((Path(self.n.active_dir)/'capture_manifest.json').read_text());self.assertEqual(manifest['requested_topics'],[]);self.assertFalse(manifest['has_rgbd_inputs'])
  finally:
   if self.n.recording:self.n.stop_recording()
if __name__=='__main__':unittest.main(verbosity=2)
