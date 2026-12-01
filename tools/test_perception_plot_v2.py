import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
import numpy as np

spec=importlib.util.spec_from_file_location('plotter',Path(__file__).with_name('analyze_perception_exp_v2.py'))
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)

class PlotTests(unittest.TestCase):
    def test_frame_rotation_and_offset(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)
            (p/'poses.csv').write_text('t_msg,x,y,z,qx,qy,qz,qw\n1,2,3,0,0,0,0.7071067811865476,0.7071067811865476\n')
            (p/'tf.json').write_text(json.dumps([dict(parent='base_link',child='camera_link',translation=[.1,0,0],quaternion=[0,0,0,1])]))
            view=m.CameraBEV(p/'poses.csv',p/'tf.json',1)
            self.assertTrue(view.valid)
            np.testing.assert_allclose(view.points([[2,4.1]]),[[1,0]],atol=1e-10)
            np.testing.assert_allclose(view.base,[-.1,0],atol=1e-10)
    def test_missing_poses_do_not_fabricate_camera(self):
        view=m.CameraBEV('/nonexistent','/nonexistent',1)
        self.assertFalse(view.valid)
    def test_repeat_source_samples_deduplicated(self):
        rows=[dict(t_wall=3,t_msg=1,track_id=2,is_dynamic=0),dict(t_wall=4,t_msg=1,track_id=2,is_dynamic=1)]
        out=m.dedup(rows);self.assertEqual(len(out),1);self.assertEqual(out[0]['is_dynamic'],1)
    def test_no_matching_through_loss_or_distant_objects(self):
        ref=[dict(t_msg=1,obs_x=0,obs_y=0)]
        rows=[dict(t_msg=1,obs_x=2,obs_y=0),dict(t_msg=2,obs_x=0,obs_y=0)]
        self.assertEqual(m.match_candidate(rows,ref),[])
    def test_missing_auxiliary_fields_stay_nan(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'frames.csv';p.write_text('t_wall,raw_box_x,raw_box_y\n1,2,3\n')
            row=m.read_csv(p)[0];self.assertEqual(row['obs_x'],2);self.assertTrue(np.isnan(row['frs_vx']))
    def test_tracks_do_not_join_across_ids(self):
        _,v=m.separated([0,.1],[1.,2.],[1,2]);self.assertTrue(np.isnan(v[1]))

if __name__=='__main__':unittest.main()
