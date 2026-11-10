#!/usr/bin/env python3
import argparse
import copy
import json
import math
from pathlib import Path
import time
from sphere_projection import sphere_center_from_pixel_circle
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image,CameraInfo
from rclpy.qos import qos_profile_sensor_data
import tf2_geometry_msgs
from tf2_ros import Buffer,TransformListener
parser=argparse.ArgumentParser()
parser.add_argument('--output-prefix',required=True)
args=parser.parse_args()
prefix=Path(args.output_prefix)
if prefix.with_suffix('.json').exists() or prefix.with_suffix('.png').exists(): parser.error('Output exists')
prefix.parent.mkdir(parents=True,exist_ok=True)
rclpy.init(args=[])
n=rclpy.create_node('sphere_projection_geometry_audit')
b=Buffer();listener=TransformListener(b,n)
images=[];truth=[];infos=[]
n.create_subscription(Image,'/bluerov2/image',lambda m:images.append(m),qos_profile_sensor_data)
n.create_subscription(CameraInfo,'/bluerov2/camera_info',lambda m:infos.append(m),qos_profile_sensor_data)
n.create_subscription(PoseStamped,'/bluerov2/target_pose_gt_stamped',lambda m:truth.append(m),qos_profile_sensor_data)
def stamp(m):return m.header.stamp.sec*1000000000+m.header.stamp.nanosec
try:
    deadline=time.monotonic()+5
    while time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=.02)
    if len(images)<2 or not truth or not infos:raise RuntimeError('Missing image, truth or intrinsics')
    image=images[-2]
    actual=min(truth,key=lambda m:abs(stamp(m)-stamp(image)))
    if abs(stamp(actual)-stamp(image))>5000000:raise RuntimeError('No nearby truth stamp')
    actual=copy.deepcopy(actual);actual.header.frame_id='world';actual.header.stamp=image.header.stamp
    actual=b.transform(actual,'bluerov2/camera_optical').pose.position
    frame=CvBridge().imgmsg_to_cv2(image,'bgr8')
    hsv=cv2.cvtColor(frame,cv2.COLOR_BGR2HSV)
    mask=cv2.inRange(hsv,np.array([0,90,70],np.uint8),np.array([30,255,255],np.uint8))
    mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
    contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    contour=max(contours,key=cv2.contourArea)
    fx,fy,cx,cy=[infos[-1].k[i] for i in [0,4,2,5]]
    moments=cv2.moments(contour)
    u=moments['m10']/moments['m00'];v=moments['m01']/moments['m00']
    c=np.array([(u-cx)/fx,(v-cy)/fy])
    normalized=contour.astype(np.float32)
    normalized[:,:,0]=(normalized[:,:,0]-cx)/fx
    normalized[:,:,1]=(normalized[:,:,1]-cy)/fy
    _,radpx=cv2.minEnclosingCircle(contour)
    _,a=cv2.minEnclosingCircle(normalized)
    axes=cv2.fitEllipse(normalized)[1] if len(contour)>=5 else None
    radius=.015
    results=[]
    def record(name,z,conic=False):
        xy=c*((z*z-radius*radius)/z if conic else z)
        xyz=[float(xy[0]),float(xy[1]),float(z)]
        results.append({'method':name,'camera_xyz_m':xyz,'error_m':math.dist(xyz,[actual.x,actual.y,actual.z])})
    record('existing_circle_scale_0.99',fx*.03*.99/(2*radpx))
    _,_,width,height=cv2.boundingRect(contour)
    box_diameter=.5*(width+height)
    if box_diameter>=45 and len(contour)>=5:
        try: legacy_diameter=float(np.mean(cv2.fitEllipse(contour)[1]))
        except cv2.error: legacy_diameter=box_diameter
    else: legacy_diameter=2*radpx
    record('legacy_adaptive_scale_0.99',fx*.03*.99/legacy_diameter)
    A=1+a*a+float(c@c)
    z=radius*math.sqrt((A+math.sqrt(A*A-4*a*a*float(c@c)))/(2*a*a))
    record('sphere_conic_major_scale_1',z,True)
    record('sphere_conic_major_scale_0.99',z*.99,True)
    for margin in [0.,.5]:
        for scale in [1.,.99]:
            xyz=sphere_center_from_pixel_circle(u,v,radpx,fx,fy,cx,cy,radius,margin,scale)
            label='1' if scale==1. else '0.99'
            results.append({'method':f'pixel_circle_conic_margin_{margin}_scale_{label}',
                            'camera_xyz_m':xyz,'error_m':math.dist(xyz,[actual.x,actual.y,actual.z])})
    if axes:
        minor=min(axes)/2
        record('sphere_conic_minor_scale_1',radius*math.sqrt(1+1/(minor*minor)),True)
    result={'image_stamp_ns':stamp(image),'truth_image_difference_ns':stamp(min(truth,key=lambda m:abs(stamp(m)-stamp(image))))-stamp(image),
            'intrinsics':{'fx':fx,'fy':fy,'cx':cx,'cy':cy},'centroid_px':[u,v],
            'contour_area_px':cv2.contourArea(contour),'circle_radius_px':radpx,'normalized_major_radius':a,
            'normalized_ellipse_axes':axes,'truth_camera_xyz_m':[actual.x,actual.y,actual.z],'results':results}
    out=Path('/mnt/c/Users/A/Documents/ChatGPT/大四毕设/output')
    cv2.imwrite(str(prefix.with_suffix('.png')),frame)
    prefix.with_suffix('.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
finally:
    n.destroy_node();rclpy.shutdown()
