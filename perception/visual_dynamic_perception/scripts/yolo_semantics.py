#!/usr/bin/python3
"""YOLOX-tiny COCO semantic proposals; motion is decided by depth tracking, never by class."""
import argparse
import json
import os
import sys
import time
from pathlib import Path
import cv2
import numpy as np

DEFAULT_HBM_MODEL = '/opt/hobot/model/s100/basic/yolo11n_detect_nashe_640x640_nv12.hbm'
PYDEV_DEMO_ROOT = '/app/pydev_demo'

COCO = ('person bicycle car motorcycle airplane bus train truck boat traffic_light fire_hydrant stop_sign parking_meter bench bird cat dog horse sheep cow elephant bear zebra giraffe backpack umbrella handbag tie suitcase frisbee skis snowboard sports_ball kite baseball_bat baseball_glove skateboard surfboard tennis_racket bottle wine_glass cup fork knife spoon bowl banana apple sandwich orange broccoli carrot hot_dog pizza donut cake chair couch potted_plant bed dining_table toilet tv laptop mouse remote keyboard cell_phone microwave oven toaster sink refrigerator book clock vase scissors teddy_bear hair_drier toothbrush').split()


class YOLOSemantics:
    def __init__(self, model, confidence=.45):
        self.net=cv2.dnn.readNetFromONNX(str(model))
        self.confidence=confidence
        grids=[];strides=[]
        for stride in (8,16,32):
            x,y=np.meshgrid(np.arange(416//stride),np.arange(416//stride))
            grids.append(np.stack((x,y),axis=2).reshape(-1,2));strides.append(np.full((len(grids[-1]),1),stride))
        self.grid=np.concatenate(grids);self.stride=np.concatenate(strides)

    def infer(self, image):
        h,w=image.shape[:2];ratio=min(416/h,416/w)
        padded=np.full((416,416,3),114,np.uint8)
        resized=cv2.resize(image,(int(w*ratio),int(h*ratio)))
        padded[:resized.shape[0],:resized.shape[1]]=resized
        # Official YOLOX deployment preprocessing: BGR, 0..255, no mean/std.
        self.net.setInput(cv2.dnn.blobFromImage(padded))
        pred=self.net.forward()[0]
        centers=(pred[:,:2]+self.grid)*self.stride
        sizes=np.exp(np.clip(pred[:,2:4],-20,20))*self.stride
        scores=pred[:,4,None]*pred[:,5:]
        classes=np.argmax(scores,axis=1);conf=scores[np.arange(len(scores)),classes]
        boxes=np.column_stack((centers-sizes/2,sizes))/ratio # x,y,w,h
        result=[]
        for cls in np.unique(classes[conf>=self.confidence]):
            indices=np.flatnonzero((classes==cls)&(conf>=self.confidence))
            keep=cv2.dnn.NMSBoxes(boxes[indices].tolist(),conf[indices].tolist(),self.confidence,.45)
            for i in np.asarray(keep,dtype=int).ravel():
                index=indices[i];x,y,bw,bh=boxes[index]
                x1,y1=max(0.,float(x)),max(0.,float(y));x2,y2=min(float(w),float(x+bw)),min(float(h),float(y+bh))
                if x2>x1 and y2>y1:result.append((x1,y1,x2,y2,int(cls),float(conf[index])))
        return result


class BPUYOLO11:
    """Ultralytics YOLO11n inference on D-Robotics BPU via hbm_runtime."""

    def __init__(self, model_path, confidence=.45, nms_thres=.45):
        import hbm_runtime
        if PYDEV_DEMO_ROOT not in sys.path:
            sys.path.append(PYDEV_DEMO_ROOT)
        import utils.preprocess_utils as preprocess
        import utils.postprocess_utils as postprocess
        self._preprocess = preprocess
        self._postprocess = postprocess
        self.model = hbm_runtime.HB_HBMRuntime(str(model_path))
        self.model_name = self.model.model_names[0]
        self.input_names = self.model.input_names[self.model_name]
        self.output_names = self.model.output_names[self.model_name]
        self.input_shapes = self.model.input_shapes[self.model_name]
        self.output_quants = self.model.output_quants[self.model_name]
        self.input_H = self.input_shapes[self.input_names[0]][1]
        self.input_W = self.input_shapes[self.input_names[0]][2]
        self.score_thres = confidence
        self.conf_thres_raw = -np.log(1.0 / self.score_thres - 1.0)
        self.nms_thresh = nms_thres
        self.resize_type = 1
        self.strides = [8, 16, 32]
        self.anchor_sizes = [80, 40, 20]
        self.weights_static = np.arange(16, dtype=np.float32)[np.newaxis, np.newaxis, :]
        self.model.set_scheduling_params(priority={self.model_name: 0}, bpu_cores={self.model_name: [0]})

    def infer(self, image):
        img_h, img_w = image.shape[:2]
        resize_img = self._preprocess.resized_image(image, self.input_W, self.input_H, self.resize_type)
        y, uv = self._preprocess.bgr_to_nv12_planes(resize_img)
        outputs = self.model.run({self.model_name: {self.input_names[0]: y, self.input_names[1]: uv}})[self.model_name]
        fp32_outputs = self._postprocess.dequantize_outputs(outputs, self.output_quants)
        all_dbboxes, all_scores, all_ids = [], [], []
        for i, (stride, anchor_size) in enumerate(zip(self.strides, self.anchor_sizes)):
            cls_key = self.output_names[2 * i]
            box_key = self.output_names[2 * i + 1]
            scores, ids, valid_indices = self._postprocess.filter_classification(fp32_outputs[cls_key], self.conf_thres_raw)
            if len(valid_indices) == 0:
                continue
            dbboxes = self._postprocess.decode_boxes(fp32_outputs[box_key], valid_indices, anchor_size, stride, self.weights_static)
            all_dbboxes.append(dbboxes)
            all_scores.append(scores)
            all_ids.append(ids)
        if not all_dbboxes:
            return []
        dbboxes = np.concatenate(all_dbboxes, axis=0)
        scores = np.concatenate(all_scores, axis=0)
        ids = np.concatenate(all_ids, axis=0)
        keep = self._postprocess.NMS(dbboxes, scores, ids, self.nms_thresh)
        if len(keep) == 0:
            return []
        xyxy = self._postprocess.scale_coords_back(dbboxes[keep], img_w, img_h, self.input_W, self.input_H, self.resize_type)
        return [
            (max(0.0, float(b[0])), max(0.0, float(b[1])), min(float(img_w), float(b[2])), min(float(img_h), float(b[3])), int(c), float(s))
            for b, c, s in zip(xyxy, ids[keep], scores[keep])
            if min(float(img_w), float(b[2])) > max(0.0, float(b[0])) and min(float(img_h), float(b[3])) > max(0.0, float(b[1]))
        ]


def main():
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from sensor_msgs.msg import Image
    from vision_msgs.msg import Detection2DArray,Detection2D,ObjectHypothesisWithPose
    from std_msgs.msg import String
    from cv_bridge import CvBridge
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model',default=str(Path(__file__).resolve().parents[1]/'models/yolox_tiny.onnx'))
    parser.add_argument('--hbm-model',default=os.environ.get('YOLO_HBM_MODEL',DEFAULT_HBM_MODEL))
    parser.add_argument('--calibration',required=True)
    parser.add_argument('--hz',type=float,default=0.)
    args,ros_args=parser.parse_known_args()
    cv2.setNumThreads(2)
    backend=os.environ.get('YOLO_BACKEND','auto').lower()
    use_bpu=False
    if backend in ('auto','bpu') and os.path.exists(args.hbm_model) and os.path.isdir(PYDEV_DEMO_ROOT):
        try:
            detector=BPUYOLO11(args.hbm_model)
            model_tag='YOLO11n-BPU'
            use_bpu=True
        except Exception as exc:
            if backend=='bpu':
                raise
            print(f'[yolo_semantics] BPU init failed ({exc}); falling back to ONNX CPU',file=sys.stderr)
    if not use_bpu:
        detector=YOLOSemantics(args.model)
        model_tag='YOLOX-tiny'
    run_hz=args.hz if args.hz>0 else (10.0 if use_bpu else 5.0)
    undistort=os.environ.get('YOLO_UNDISTORT','0')=='1'
    calibration=json.loads(Path(args.calibration).read_text())
    fx,fy,cx,cy=calibration['color_intrinsics'];k=np.array([[fx,0,cx],[0,fy,cy],[0,0,1]],float)
    maps=cv2.initUndistortRectifyMap(k,np.array(calibration['color_distortion']),None,k,tuple(calibration['color_size']),cv2.CV_32FC1)
    rclpy.init(args=ros_args);node=rclpy.create_node('yolo_semantic_assist');bridge=CvBridge();latest=[None];last=[None]
    import threading
    wake=threading.Event();stop_flag=[False]
    pub=node.create_publisher(Detection2DArray,'/detection/semantic_boxes',5)
    overlay=node.create_publisher(Image,'/detection/semantic_image',2)
    status=node.create_publisher(String,'/detection/semantic_status',5)
    def image_cb(msg):
        latest[0]=msg
        wake.set()
    subscription=node.create_subscription(Image,'/camera/color/image_raw',image_cb,QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE))
    def process_once():
        msg=latest[0]
        if msg is None:return
        stamp=(msg.header.stamp.sec,msg.header.stamp.nanosec)
        if stamp==last[0]:return
        age=node.get_clock().now().nanoseconds*1e-9-(stamp[0]+stamp[1]*1e-9)
        if age<-.35 or age>.65:return
        last[0]=stamp;start=time.monotonic()
        raw_img=bridge.imgmsg_to_cv2(msg,'bgr8')
        image=cv2.remap(raw_img,*maps,cv2.INTER_LINEAR) if undistort else raw_img
        detections=detector.infer(image)
        person_only=os.environ.get('PERSON_ONLY','1')=='1'
        draw_overlay=overlay.get_subscription_count()>0
        output=Detection2DArray();output.header=msg.header
        for x1,y1,x2,y2,cls,score in detections:
            if person_only and COCO[cls]!='person':continue
            detection=Detection2D();detection.header=msg.header
            detection.bbox.center.position.x=(x1+x2)/2;detection.bbox.center.position.y=(y1+y2)/2
            detection.bbox.size_x=x2-x1;detection.bbox.size_y=y2-y1
            hypothesis=ObjectHypothesisWithPose();hypothesis.hypothesis.class_id=COCO[cls];hypothesis.hypothesis.score=score
            detection.results=[hypothesis];output.detections.append(detection)
            if draw_overlay:
                cv2.rectangle(image,(int(x1),int(y1)),(int(x2),int(y2)),(0,200,255),2)
                cv2.putText(image,f'{COCO[cls]} {score:.2f}',(int(x1),max(15,int(y1)-5)),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,200,255),1)
        pub.publish(output)
        if draw_overlay:
            image_msg=bridge.cv2_to_imgmsg(image,'bgr8');image_msg.header=msg.header;overlay.publish(image_msg)
        diagnostic=String();diagnostic.data=json.dumps(dict(model=model_tag,detections=len(detections),inference_ms=round((time.monotonic()-start)*1000,2),input_age_ms=round(age*1000,2)))
        status.publish(diagnostic)
    def worker():
        while not stop_flag[0]:
            wake.wait(timeout=0.5)
            wake.clear()
            if not stop_flag[0]:
                process_once()
    t=threading.Thread(target=worker,daemon=True);t.start()
    node.get_logger().info(f'YOLO semantics enabled ({model_tag}, event-driven); object class alone never declares motion')
    try:
        rclpy.spin(node)
    finally:
        stop_flag[0]=True;wake.set();t.join(timeout=1.0)


if __name__=='__main__':main()
