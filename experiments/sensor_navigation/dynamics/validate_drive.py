#!/usr/bin/env python3
"""Open-plane motor-controller validation, independent of maps and navigation.

Run the same forward/reverse/stop/height sequence at three starting heights.
IMU and encoders are the ONLY control feedback. Physics velocities below are
read exclusively for independent evaluation. --controller-root permits replay
of a frozen old controller, vmc, parameters and pid_params snapshot.
"""
import argparse,json,sys,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--reference',type=Path,required=True)
    parser.add_argument('--controller-root',type=Path)
    parser.add_argument('--legacy',action='store_true')
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    if args.controller_root:sys.path.insert(0,str(args.controller_root.resolve()))
    from controller import SlashSim
    from model import create_model,A
    xml=create_model(args.output/'model',args.reference,beam=2.)
    tree=ET.parse(xml);world=tree.getroot().find('worldbody')
    # An open flat plant fixture, not the navigation scene. No obstacle masking
    # or scene changes occur in any navigation experiment.
    for geom in list(world.findall('geom')):
        if geom.get('name') in ['left_wall','right_wall','back_wall','end_wall','low_beam']:world.remove(geom)
    tree.write(xml)
    results=[]
    for height in [.18,.25,.32]:
        plant=SlashSim(xml=str(xml))
        if not args.legacy:plant.configure_navigation_drive()
        rows=[]
        for _ in range(int(36/.002)):
            t=plant.d.time
            goal=0. if t<3 else (.3 if t<9 else (0. if t<13 else (-.2 if t<19 else (0. if t<22 else (.3 if t<30 else 0.)))))
            plant.target_vel=goal
            plant.target_h=height if t<22 else (.32 if t<24 else (.16 if t<27 else .32))
            plant.step()
            if len(plant.log['t'])%10==0:
                rotation=plant.d.xmat[plant._base].reshape(3,3)@A
                actual=float((rotation.T@plant.d.qvel[:3])[0])
                rows.append([t,goal,plant.vel_sp,actual,plant.log['vel_f'][-1],plant.log['pitch'][-1],plant.log['h_meas'][-1],plant.speed_ctrl.dbg_p,plant.speed_ctrl.dbg_i])
        r=np.array(rows);np.savez_compressed(args.output/f'height_{height:.2f}.npz',rows=r)
        forward=(r[:,0]>=3)&(r[:,0]<9);reverse=(r[:,0]>=13)&(r[:,0]<19);varying=(r[:,0]>=22)&(r[:,0]<30);active=r[:,0]>=3
        result=dict(start_height_m=height,forward_peak_mps=float(r[forward,3].max()),
                    forward_steady_mean_mps=float(r[(r[:,0]>7)&(r[:,0]<9),3].mean()),
                    reverse_peak_mps=float(r[reverse,3].min()),height_change_peak_mps=float(r[varying,3].max()),
                    final_speed_mps=float(r[-1,3]),max_abs_pitch_deg=float(np.rad2deg(abs(r[active,5]).max())),
                    min_actual_leg_height_m=float(r[active,6].min()),
                    wheel_body_velocity_rmse_mps=float(np.sqrt(np.mean((r[active,3]-r[active,4])**2))))
        result['stable']=bool(np.isfinite(r).all() and result['max_abs_pitch_deg']<20 and result['min_actual_leg_height_m']>=.14)
        result['tracking_bounds_passed']=bool(result['stable'] and result['forward_peak_mps']<.38 and
            result['height_change_peak_mps']<.38 and abs(result['reverse_peak_mps'])<.28 and abs(result['final_speed_mps'])<.05)
        results.append(result);print(json.dumps(result),flush=True)
    summary=dict(policy='legacy' if args.legacy else 'acceleration-limited reference + separated integral + sign-aware stop capture',
                 controller_source=str(args.controller_root or Path(__file__).parent),cases=results,
                 control_feedback='IMU and joint/wheel encoders only',truth_usage='Offline metrics only',
                 scope='Open-plane component protocol; not a navigation success rate.')
    (args.output/'results.json').write_text(json.dumps(summary,indent=2)+'\n')
    if not args.legacy and not all(r['tracking_bounds_passed'] for r in results):raise RuntimeError('Drive regression failed')


if __name__=='__main__':main()
