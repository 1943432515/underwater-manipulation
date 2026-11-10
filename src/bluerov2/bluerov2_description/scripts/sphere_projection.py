"""Experimental known-radius sphere projection inversion; no ROS dependency."""
import math


def sphere_center_from_pixel_circle(u, v, radius_px, fx, fy, cx, cy,
                                    sphere_radius, margin_px=0.5, depth_scale=1.0):
    values=(u,v,radius_px,fx,fy,cx,cy,sphere_radius,margin_px,depth_scale)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("Projection inputs must be finite")
    if min(radius_px,fx,fy,sphere_radius,depth_scale)<=0 or margin_px<0:
        raise ValueError("Sizes and scale must be positive; margin must be nonnegative")
    if not math.isclose(fx,fy,rel_tol=1e-6):
        raise ValueError("Pixel-circle inversion currently requires equal focal lengths")
    a=(radius_px+margin_px)/fx
    x,y=(u-cx)/fx,(v-cy)/fy
    c2=x*x+y*y
    total=1+a*a+c2
    z=sphere_radius*math.sqrt((total+math.sqrt(total*total-4*a*a*c2))/(2*a*a))*depth_scale
    factor=(z*z-sphere_radius*sphere_radius)/z
    result=(x*factor,y*factor,z)
    if not all(math.isfinite(value) for value in result) or z<=sphere_radius:
        raise ValueError("Projection does not yield a finite sphere in front of camera")
    return result
