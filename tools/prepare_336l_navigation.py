#!/usr/bin/env python3
"""Build live 336L robot-frame parameters from a single calibration/mount pair."""
import argparse,json,hashlib
from pathlib import Path
import yaml
from navigation_geometry import Geometry,mounting
import numpy as np
from scipy.spatial.transform import Rotation


def prepare(calibration,mount_file,serial=None):
    mount=yaml.safe_load(Path(mount_file).read_text())
    g=Geometry.load(calibration,mount['base_camera_xyz'],mount['base_camera_quaternion'])
    if serial and g.report.get('camera_serial')!=serial:raise ValueError('Calibration serial does not match selected camera')
    p=dict(calibration_file=str(Path(calibration).resolve()),base_camera_xyz=list(map(float,mount['base_camera_xyz'])),
           base_camera_quaternion=list(map(float,mount['base_camera_quaternion'])),max_source_age=.3)
    return g,p


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--calibration',required=True);ap.add_argument('--mount',required=True)
    ap.add_argument('--serial');ap.add_argument('--output',required=True);ap.add_argument('--record-map');ap.add_argument('--check-map');ap.add_argument('--detector');ap.add_argument('--registered',action='store_true')
    a=ap.parse_args();g,p=prepare(a.calibration,a.mount,a.serial)
    identity=g.identity;signature=g.signature
    p['geometry_signature']=signature
    p['use_stamped_leg_height']=True
    if a.check_map:
        metadata=Path(a.check_map+'.navigation_geometry.json')
        if not metadata.exists() or json.loads(metadata.read_text()).get('signature')!=signature:
            raise ValueError('Map/calibration geometry mismatch. Build a v2 map with run_336l_vins_mapping.sh; legacy maps are preserved.')
    if a.record_map:
        Path(a.record_map+'.navigation_geometry.json').write_text(json.dumps(dict(identity=identity,signature=signature),indent=2)+'\n')
    dest=Path(a.output);dest.parent.mkdir(parents=True,exist_ok=True)
    optical=np.array([[0,0,1],[-1,0,0],[0,-1,0]])
    camera=g.base_color if a.registered else g.base_depth
    intrinsics=g.report['color_intrinsics' if a.registered else 'depth_intrinsics']
    planner={'grid_map.depth_extrinsic_xyz':camera[:3,3].tolist(),
             'grid_map.depth_extrinsic_rpy':Rotation.from_matrix(camera[:3,:3]@optical.T).as_euler('xyz',degrees=True).tolist(),
             **dict(zip(['grid_map.fx','grid_map.fy','grid_map.cx','grid_map.cy'],map(float,intrinsics)))}
    dest.write_text(yaml.safe_dump({'/odom_to_tf':{'ros__parameters':p},'/perception_imu_base':{'ros__parameters':p},
                                  '/haven_planner_node':{'ros__parameters':planner}},sort_keys=False))
    if a.detector:
        f=Path(a.detector);data=yaml.safe_load(f.read_text());d=data['/dynamic_detector']['ros__parameters']['onboard_detector']
        d['body_to_camera']=g.base_depth.ravel().tolist();d['body_to_camera_color']=g.base_color.ravel().tolist()
        if a.registered:d['body_to_camera']=g.base_color.ravel().tolist()
        f.write_text(yaml.safe_dump(data,sort_keys=False))
    print(json.dumps({'geometry_version':2,'serial':g.report.get('camera_serial'),'base_camera':g.base_camera.tolist()}))
if __name__=='__main__':main()
