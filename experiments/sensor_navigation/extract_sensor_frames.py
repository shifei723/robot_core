#!/usr/bin/env python3
"""Extract original recorded stereo/depth frames; never regenerate images for the report."""
import argparse,json
from pathlib import Path
import numpy as np,yaml,rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
ap=argparse.ArgumentParser();ap.add_argument('bag',type=Path);ap.add_argument('output',type=Path);ap.add_argument('--times',type=float,nargs='+',default=[11.,28.]);a=ap.parse_args()
metadata=yaml.safe_load((a.bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=str(a.bag),storage_id=metadata['storage_identifier']),rosbag2_py.ConverterOptions('',''))
topics={'/camera/left_ir/image_raw':'left_ir','/camera/right_ir/image_raw':'right_ir','/camera/depth/image_raw':'depth'}
reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)));best={};errors={};stamps={}
while reader.has_next():
 topic,data,received=reader.read_next();m=deserialize_message(data,Image);t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9-1
 for i,target in enumerate(a.times):
  key=f'{topics[topic]}_{i}';error=abs(t-target)
  if error<errors.get(key,1e9):
   dtype='<u2' if m.encoding=='16UC1' else 'u1';image=np.frombuffer(m.data,dtype).reshape(m.height,m.step//np.dtype(dtype).itemsize)[:,:m.width].copy()
   best[key]=image;errors[key]=error;stamps[key]=t
np.savez_compressed(a.output,**best);a.output.with_suffix('.json').write_text(json.dumps(dict(times=a.times,source_stamps=stamps,method='Original rosbag image deserialization; no rerendering'),indent=2))
