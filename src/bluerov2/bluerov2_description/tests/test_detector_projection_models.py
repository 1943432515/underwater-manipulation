import importlib.util
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock
import cv2
from sensor_msgs.msg import Image,CameraInfo
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'scripts'))
spec=importlib.util.spec_from_file_location('detector',root/'scripts/visual_target_detector.py')
m=importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
params=dict(hue_low=0,min_saturation=90,min_value=70,hue_high=30,min_area_px=30.,
            min_diameter_px=4.,max_diameter_px=250.,sphere_diameter=.03)
fixtures=[root/'docs/sphere_projection_comparison'/f'y{v}.json' for v in ['000','005','010']]
fixtures += [root/'docs/sphere_projection_holdout'/f'{v}.json' for v in ['near','far']]
for path in fixtures:
    data=json.loads(path.read_text())
    image=cv2.imread(str(path.with_suffix('.png')))
    c=data['intrinsics']
    info=CameraInfo()
    info.k=[c['fx'],0.,c['cx'],0.,c['fy'],c['cy'],0.,0.,1.]
    info.header.frame_id='camera_optical'
    old=next((v for v in data['results'] if v['method']=='legacy_adaptive_scale_0.99'),None)
    if old is None:old=next(v for v in data['results'] if v['method']=='existing_circle_scale_0.99')
    new=next(v for v in data['results'] if v['method']=='pixel_circle_conic_margin_0.5_scale_1')
    for model,expected in [('legacy',old),('sphere_conic',new)]:
        node=NS(camera_info=info,bridge=NS(imgmsg_to_cv2=lambda *a,**k:image),
                get_parameter=lambda name:NS(value=params[name]),depth_scale=.99,diameter_switch_px=45.,
                projection_model=model,sphere_radius_margin_px=.5,sphere_projection_scale=1.,
                latest_detection=None,get_logger=lambda:Mock())
        message=Image()
        message.header.stamp.sec=123
        message.header.frame_id='camera'
        m.VisualTargetDetector.on_image(node,message)
        assert node.latest_detection is not None,(path,model)
        p=node.latest_detection.pose.position
        assert math.dist((p.x,p.y,p.z),expected['camera_xyz_m'])<1e-7,(path,model)
        assert node.latest_detection.header.stamp.sec==123
        assert node.latest_detection.header.frame_id=='camera_optical'
print('PASS: legacy and candidate detector callbacks match five real-image fixtures and preserve source stamps')
