#!/usr/bin/env python3
"""Standalone contact-dynamics verification before sensor/navigation integration."""
import argparse,json,sys
from pathlib import Path
import numpy as np,mujoco
from controller import SlashSim
from model import create_model,A
ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,required=True);ap.add_argument('--reference',type=Path,required=True);a=ap.parse_args()
xml=create_model(a.output/'model',a.reference)
s=SlashSim(xml=str(xml));dt=.002;rows=[]
for _ in range(int(34/dt)):
 t=s.d.time
 s.target_h=.25 if t<6 else (.32 if t<12 else (.15 if t<24 else .32))
 s.target_vel=.15 if 12<t<22 else 0.
 s.target_yaw_rate=.2 if 24<t<28 else 0.
 if 4.<t<4.1:s.push(4.,.1,fx=10.)
 s.step()
 if len(s.log['t'])%10==0:
  R=s.d.xmat[s._base].reshape(3,3);v=R.T@s.d.qvel[:3]
  row={k:s.log[k][-1] for k in ['t','pitch','roll','h_meas','h_set','vel_f','base_x','base_y','base_z','tau_L','tau_R','tau_hip','on_ground']}
  row['qpos']=s.d.qpos.copy();row['hip_force_peak']=float(np.max(np.abs(s.d.actuator_force[:4])));row['forward_true']=float(v[1]);rows.append(row)
np.savez_compressed(a.output/'telemetry.npz',**{k:np.array([r[k] for r in rows]) for k in rows[0]})
steady=[r for r in rows if r['t']>3];result=dict(model='MuJoCo 3.3.7 free-base closed-chain contact dynamics',duration=s.d.time,max_abs_pitch_deg=float(np.rad2deg(max(abs(r['pitch']) for r in steady))),max_abs_roll_deg=float(np.rad2deg(max(abs(r['roll']) for r in steady))),min_height=min(r['h_meas'] for r in steady),max_height=max(r['h_meas'] for r in steady),max_hip_force=max(r['hip_force_peak'] for r in steady),final_position=s.d.qpos[:3].tolist(),finite=bool(np.isfinite(s.d.qpos).all()))
result['passed']=result['finite'] and result['max_abs_pitch_deg']<20 and result['max_abs_roll_deg']<15 and result['min_height']>.13
(a.output/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
