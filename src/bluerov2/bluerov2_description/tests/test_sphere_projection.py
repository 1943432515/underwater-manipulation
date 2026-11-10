from pathlib import Path
import importlib.util
import json
import math
root=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('sphere_projection',root/'scripts/sphere_projection.py')
m=importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
fx=554.3827056884766
radius=.015
cases=0
for x in [-.1,0.,.1]:
    for y in [-.07,.07]:
        for z in [.2,.3,.4,.6]:
            denom=z*z-radius*radius
            projected_x=x*z/denom
            projected_y=y*z/denom
            a=radius*math.sqrt(x*x+y*y+z*z-radius*radius)/denom
            result=m.sphere_center_from_pixel_circle(320+fx*projected_x,200+fx*projected_y,fx*a-.5,fx,fx,320,200,radius)
            assert math.dist(result,(x,y,z))<1e-10,(result,(x,y,z))
            cases+=1
fixtures=[root/'docs/sphere_projection_comparison'/f'y{label}.json' for label in ['000','005','010']]
fixtures += [root/'docs/sphere_projection_holdout'/f'{label}.json' for label in ['near','far']]
for path in fixtures:
    data=json.loads(path.read_text())
    camera=data['intrinsics']
    result=m.sphere_center_from_pixel_circle(*data['centroid_px'],data['circle_radius_px'],camera['fx'],camera['fy'],camera['cx'],camera['cy'],radius)
    recorded=next(row for row in data['results'] if row['method']=='pixel_circle_conic_margin_0.5_scale_1')
    assert math.dist(result,recorded['camera_xyz_m'])<1e-12
    assert math.dist(result,data['truth_camera_xyz_m'])<.002,path
for replacement in [dict(radius_px=-1),dict(fy=fx*1.1),dict(u=float('nan'))]:
    kwargs=dict(u=320.,v=200.,radius_px=20.,fx=fx,fy=fx,cx=320.,cy=200.,sphere_radius=radius)
    kwargs.update(replacement)
    try:m.sphere_center_from_pixel_circle(**kwargs)
    except ValueError:pass
    else:raise AssertionError(replacement)
print(f'PASS: {cases} ideal sphere round trips, five real-image fixtures, invalid-input rejection')
