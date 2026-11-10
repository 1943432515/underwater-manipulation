#!/usr/bin/env python3
from pathlib import Path
import argparse
from ament_index_python.packages import get_package_share_directory
import json
import math
import xml.etree.ElementTree as ET
parser=argparse.ArgumentParser()
parser.add_argument('--output',required=True)
args=parser.parse_args()
output=Path(args.output)
if output.exists():parser.error('Output exists')
p=Path(get_package_share_directory('reach_description'))/'description/alpha_5/standard_jaws/standard_jaws.urdf.xacro'
root=ET.parse(p).getroot()
rows=[]
for angle in [0.,.08,.25,.30,.35,.4]:
    edges=[]
    for suffix in ['rs1_130','rs1_139']:
        joint=next(e for e in root.iter('joint') if e.attrib.get('name','').endswith(suffix+'_joint'))
        link=next(e for e in root.iter('link') if e.attrib.get('name','').endswith(suffix+'_link'))
        collision=next(e for e in link.findall('collision') if e.attrib['name']=='jaw_tip_collision')
        origin=[float(v) for v in joint.find('origin').attrib['xyz'].split()]
        axis=float(joint.find('axis').attrib['xyz'].split()[0])
        local=[float(v) for v in collision.find('origin').attrib['xyz'].split()]
        size=[float(v) for v in collision.find('geometry/box').attrib['size'].split()]
        theta=axis*angle
        y=origin[1]+math.cos(theta)*local[1]-math.sin(theta)*local[2]
        z=origin[2]+math.sin(theta)*local[1]+math.cos(theta)*local[2]
        half_y=abs(math.cos(theta))*size[1]/2+abs(math.sin(theta))*size[2]/2
        edges.append({'finger':suffix,'center_y_m':y,'center_z_in_jaw_base_m':z,'min_y_m':y-half_y,'max_y_m':y+half_y})
    gap=edges[0]['min_y_m']-edges[1]['max_y_m']
    rows.append({'jaw_joint_angle_rad':angle,'signed_projected_tip_gap_m':gap,'sphere_diameter_m':.03,'fingers':edges})
result={'source':str(p),'note':'Signed gap between projected collision tip boxes in jaw-base y, not mesh aperture or full-path clearance. Negative means crossed/overlapping projections, not penetration depth.','angles':rows}
output.parent.mkdir(parents=True,exist_ok=True)
output.write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps([{'angle_rad':r['jaw_joint_angle_rad'],'signed_projected_tip_gap_mm':1000*r['signed_projected_tip_gap_m']} for r in rows],indent=2))
