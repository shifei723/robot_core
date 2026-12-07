#!/usr/bin/env python3
"""Generate sensor calibration and algorithm parameters without accessing world geometry."""
import argparse
from pathlib import Path
import numpy as np,yaml
from calibration import WIDTH,HEIGHT,FX,CX,CY,R_BC,LEFT,RIGHT

def generate(directory):
    directory.mkdir(exist_ok=True,parents=True)
    for i in (0,1):
        (directory/f'cam{i}.yaml').write_text(f'''%YAML:1.0
model_type: PINHOLE
camera_name: cam{i}
image_width: {WIDTH}
image_height: {HEIGHT}
distortion_parameters:
   k1: 0.0
   k2: 0.0
   p1: 0.0
   p2: 0.0
projection_parameters:
   fx: {FX}
   fy: {FX}
   cx: {CX}
   cy: {CY}
''')
    s=f'''%YAML:1.0
imu: 1
num_of_cam: 2
imu_topic: /camera/gyro_accel/sample
image0_topic: /camera/left_ir/image_raw
image1_topic: /camera/right_ir/image_raw
world_frame_id: world
body_frame_id: body
output_path: "{directory}/vins_output/"
cam0_calib: cam0.yaml
cam1_calib: cam1.yaml
image_width: {WIDTH}
image_height: {HEIGHT}
use_gpu: 0
use_gpu_acc_flow: 0
use_gpu_ceres: 0
estimate_extrinsic: 0
multiple_thread: 1
max_cnt: 170
min_dist: 12
freq: 15
F_threshold: 1.0
show_track: 0
flow_back: 1
max_solver_time: 0.04
max_num_iterations: 8
keyframe_parallax: 8.0
acc_n: 0.03
gyr_n: 0.003
acc_w: 0.0003
gyr_w: 0.00003
g_norm: 9.81
estimate_td: 0
td: 0.0
load_previous_pose_graph: 0
save_image: 0
visualize_imu_forward: 1
'''
    for i,pos in enumerate((LEFT,RIGHT)):
        mat=np.eye(4);mat[:3,:3]=R_BC;mat[:3,3]=pos
        s+=f'body_T_cam{i}: !!opencv-matrix\n   rows: 4\n   cols: 4\n   dt: d\n   data: '+str(mat.ravel().tolist())+'\n'
    (directory/'vins_output').mkdir(exist_ok=True);(directory/'vins.yaml').write_text(s)
if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('directory',type=Path);a=ap.parse_args();generate(a.directory.resolve())
