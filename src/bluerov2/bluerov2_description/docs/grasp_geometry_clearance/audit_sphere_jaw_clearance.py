"""Read-only exact sphere/box separation for current zero-RPY jaw model."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output',required=True)
parser.add_argument('--center',type=float,nargs=3,default=[0.,0.,.21])
parser.add_argument('--radius',type=float,default=.015)
args=parser.parse_args()
output=Path(args.output)
if output.exists():parser.error('Output exists')
if not all(math.isfinite(v) for v in [*args.center,args.radius]) or args.radius<=0:parser.error('Invalid sphere')
root=Path(get_package_share_directory('reach_description'))/'description/alpha_5'
arm=ET.parse(root/'urdf.xacro').getroot()
jaws=ET.parse(root/'standard_jaws/standard_jaws.urdf.xacro').getroot()
def xyz(e,key='xyz'):return [float(v) for v in e.attrib.get(key,'0 0 0').split()]
base=next(v for v in arm.iter('joint') if v.attrib['name'].endswith('tcp_base_joint'))
assert base.attrib['type']=='fixed' and xyz(base.find('origin'),'rpy')==[0,0,0]
mount=xyz(base.find('origin'))
rows=[]
for angle in [0.,.08,.25,.30,.35,.4]:
    boxes=[]
    for suffix in ['rs1_130','rs1_139']:
        joint=next(v for v in jaws.iter('joint') if v.attrib['name'].endswith(suffix+'_joint'))
        assert xyz(joint.find('origin'),'rpy')==[0,0,0]
        axis=xyz(joint.find('axis'))
        assert axis in [[-1,0,0],[1,0,0]]
        origin=xyz(joint.find('origin'))
        delta=[args.center[i]-mount[i]-origin[i] for i in range(3)]
        theta=axis[0]*angle
        c,s=math.cos(theta),math.sin(theta)
        point=[delta[0],c*delta[1]+s*delta[2],-s*delta[1]+c*delta[2]]
        link=next(v for v in jaws.iter('link') if v.attrib['name'].endswith(suffix+'_link'))
        for collision in link.findall('collision'):
            assert xyz(collision.find('origin'),'rpy')==[0,0,0]
            center=xyz(collision.find('origin'))
            size=xyz(collision.find('geometry/box'),'size')
            outside=[max(abs(point[i]-center[i])-size[i]/2,0.) for i in range(3)]
            distance=math.sqrt(sum(v*v for v in outside))
            boxes.append({'finger':suffix,'collision':collision.attrib['name'],
                          'sphere_center_to_box_distance_m':distance,
                          'sphere_surface_clearance_m':distance-args.radius})
    rows.append({'jaw_angle_rad':angle,'minimum_surface_clearance_m':min(v['sphere_surface_clearance_m'] for v in boxes),'boxes':boxes})
result={'sphere_center_in_m1_m':args.center,'sphere_radius_m':args.radius,'m1_to_jaw_mount_xyz_m':mount,
        'angles':rows,'note':'Positive clearance proves separation from these six collision boxes at exact nominal center. Negative means overlap, not grip force. No dynamic contact, mesh, compliance or actual pose uncertainty inferred.'}
output.parent.mkdir(parents=True,exist_ok=True)
output.write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps([{'angle':v['jaw_angle_rad'],'min_clearance_mm':1000*v['minimum_surface_clearance_m']} for v in rows],indent=2))
