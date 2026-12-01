#!/usr/bin/env python3
"""Read-only export of camera/base reference data from rosbag2 SQLite.
Source the matching ROS 2 environment first. Does not start ROS nodes.
"""
import argparse
import csv
import json
from pathlib import Path
import sqlite3
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,default=Path('/data/robot_core/data/perception_exp'))
    args=parser.parse_args()
    for bag in sorted(args.root.glob('S[12]_*/raw_bag')):
        poses=[]; transforms=[]
        for db in sorted(bag.glob('*.db3')):
            con=sqlite3.connect(db.resolve().as_uri()+'?mode=ro',uri=True)
            try:
                topics={n:i for i,n in con.execute('SELECT id,name FROM topics')}
                if '/odometry_base' in topics:
                    for (data,) in con.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp',(topics['/odometry_base'],)):
                        m=deserialize_message(data,Odometry);v=m.pose.pose
                        if m.header.frame_id != 'world':
                            raise ValueError('Expected F_o/world odometry, got '+m.header.frame_id)
                        poses.append([m.header.stamp.sec+m.header.stamp.nanosec*1e-9,v.position.x,v.position.y,v.position.z,v.orientation.x,v.orientation.y,v.orientation.z,v.orientation.w])
                if '/tf_static' in topics:
                    for (data,) in con.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp',(topics['/tf_static'],)):
                        for t in deserialize_message(data,TFMessage).transforms:
                            a=t.transform.translation;b=t.transform.rotation
                            transforms.append(dict(parent=t.header.frame_id,child=t.child_frame_id,translation=[a.x,a.y,a.z],quaternion=[b.x,b.y,b.z,b.w]))
            finally:
                con.close()
        if not poses:raise RuntimeError('No /odometry_base in '+str(bag))
        output=bag.parent/'analysis_inputs';output.mkdir(exist_ok=True)
        with (output/'base_poses.csv').open('w',newline='') as f:
            w=csv.writer(f);w.writerow(['t_msg','x','y','z','qx','qy','qz','qw']);w.writerows(sorted(poses))
        (output/'static_transforms.json').write_text(json.dumps(transforms,indent=2))
        print(output,len(poses),'poses')

if __name__=='__main__':main()
