import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace
import numpy as np
import matplotlib.pyplot as plt
import perception_multiview as mv

spec=importlib.util.spec_from_file_location('api',Path(__file__).with_name('analyze_perception_exp_v5.py'))
api=importlib.util.module_from_spec(spec);spec.loader.exec_module(api)

class MultiViewTests(unittest.TestCase):
    def test_state_intervals_keep_id_changes(self):
        d=dict(t=np.array([0,.1,.2]),track_id=np.array([6,6,15]),is_dynamic=np.array([0,0,0]),is_coast=np.zeros(3))
        result=mv.intervals(d)
        self.assertEqual([r[3] for r in result],[6,15])
        self.assertEqual(result[0][2],'static')
    def test_no_state_bridge_across_missing_samples(self):
        d=dict(t=np.array([0,1]),track_id=np.array([6,6]))
        result=mv.intervals(d)
        self.assertLessEqual(result[0][1],.22)
        self.assertEqual(len(result),2)
    def test_missing_motion_state_is_unknown(self):
        result=mv.intervals(dict(t=np.array([0.,.1]),track_id=np.array([1,1])))
        self.assertEqual(result[0][2],'unknown')
    def test_missing_cloud_is_explicit_schematic(self):
        cloud=mv.read_cloud({},Path('/nonexistent'))
        self.assertTrue(cloud['schematic']);self.assertIn('非实测',cloud['source'])
    def test_empty_dynamic_cloud_is_not_relabelled_dynamic(self):
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder);points=np.array([[.0,1.,z] for z in np.linspace(-.4,.5,20)])
            np.savez(p/'cloud.npz',points_world=np.empty((0,3)),background_world=points)
            entry=dict(detector_cloud_path='cloud.npz',replay_outputs={'dynamic':{'stamp':1},'tracked':{'items':[dict(obs=[0,1],lo=[-.1,.9,-.5],hi=[.1,1.1,.6])]}})
            cloud=mv.read_cloud(entry,p)
            self.assertTrue(cloud['dynamic_output_empty']);self.assertIn('未判动态',cloud['source'])
            self.assertGreater(cloud['selected'].sum(),0)
    def test_recorded_mode_does_not_invent_frs(self):
        fig,ax=plt.subplots()
        d=dict(obs_x=np.array([0.]),obs_y=np.array([1.]),frs_vx=np.array([.1]),frs_vy=np.array([0.]))
        result=mv.frs_polygon(ax,{'view':SimpleNamespace(valid=False)},d,0,{},dict(), 'recorded',api)
        self.assertEqual(len(ax.patches),0);self.assertIn('未记录',result);plt.close(fig)
    def test_pointcloud_layout_with_padding(self):
        spec=importlib.util.spec_from_file_location('capture',Path(__file__).with_name('capture_perception_replay.py'))
        capture=importlib.util.module_from_spec(spec);spec.loader.exec_module(capture)
        points=np.array([[1.,2.,3.,0.],[4.,5.,6.,0.]],dtype='<f4')
        msg=SimpleNamespace(fields=[SimpleNamespace(name=k,offset=i*4) for i,k in enumerate(['x','y','z'])],is_bigendian=False,point_step=16,row_step=32,width=2,height=1,data=points.tobytes())
        np.testing.assert_allclose(capture.xyz(msg),[[1,2,3],[4,5,6]])

if __name__=='__main__':unittest.main()
