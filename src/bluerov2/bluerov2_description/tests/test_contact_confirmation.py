import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from contact_confirmation import BilateralContactConfirmation

fingers=['bluerov2/alpha5_rs1_130_link','bluerov2/alpha5_rs1_139_link']
pairs=[('carry_sphere_test::sphere::collision',f'bluerov2::{v}::tip') for v in fingers]
def fresh():
    c=BilateralContactConfirmation('carry_sphere_test',fingers)
    c.reset(1_000_000_000)
    return c
def feed(c,start=1_010_000_000,end=1_310_000_000,p=pairs):
    for stamp in range(start,end+1,10_000_000):c.update(stamp,stamp,stamp/1e9,p)
c=fresh();feed(c)
assert c.confirmed(1_310_000_000,1.31)
assert not c.confirmed(1_600_000_000,1.6)
assert not c.confirmed(1_310_000_000,2.5)
for invalid in [pairs[:1],pairs[:1]*2,[(a.replace('carry_sphere_test','carry_sphere_test_extra'),b) for a,b in pairs],
                [(a,b.replace('bluerov2::','other_robot::')) for a,b in pairs],[]]:
    c=fresh();feed(c,p=invalid)
    assert not c.confirmed(1_310_000_000,1.31),invalid
c=fresh()
for _ in range(100):c.update(1_010_000_000,1_010_000_000,1.01,pairs)
assert not c.confirmed(1_010_000_000,1.01)
c=fresh()
for stamp in range(1_010_000_000,1_310_000_001,10_000_000):
    c.update(stamp,stamp-1,stamp/1e9,pairs)
assert not c.confirmed(1_310_000_000,1.31)
c=fresh();feed(c,end=1_200_000_000);feed(c,start=1_300_000_000,end=1_410_000_000)
assert not c.confirmed(1_410_000_000,1.41)
c=fresh();feed(c);c.update(1_320_000_000,1_320_000_000,1.32,pairs[:1])
assert not c.confirmed(1_320_000_000,1.32)
c.reset(1_500_000_000);feed(c)
assert not c.confirmed(1_510_000_000,1.51)
print('PASS: sustained exact-target bilateral contact; reject unilateral, wrong model, duplicates, future, stale, gaps and pre-command samples')

import importlib.util
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
spec=importlib.util.spec_from_file_location('mission',Path(__file__).resolve().parents[1]/'scripts/autonomous_pick_place.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
node=NS(transport_mode="logical_attach",require_bilateral_contact=True,contact_confirmation=fresh(),
        get_clock=lambda:NS(now=lambda:NS(nanoseconds=1_500_000_000)),
        jaw_close_angle=.08,jaw_open_angle=.35,set_jaw_angle=Mock(),wait_for_gripper=Mock())
with patch.object(m.rclpy,'ok',return_value=True),patch.object(m.rclpy,'spin_once'):
    try:m.AutonomousPickPlace.close_and_verify_grasp(node,timeout=.001)
    except TimeoutError:pass
    else:raise AssertionError('No-contact closure accepted')
assert [v.args[0] for v in node.set_jaw_angle.call_args_list]==[.08,.35]
node.grasp_command_pub=Mock()
try:m.AutonomousPickPlace.send_grasp_command(node,'attach')
except RuntimeError:pass
else:raise AssertionError('Expired contact allowed attach')
node.grasp_command_pub.publish.assert_not_called()
node.require_bilateral_contact=False;node.set_jaw_angle.reset_mock()
m.AutonomousPickPlace.close_and_verify_grasp(node)
node.set_jaw_angle.assert_called_once_with(.08)
node.wait_for_gripper.assert_called_once_with(.08)
print('PASS: missing contact reopens jaws; expired contact blocks publishing attach; legacy path preserved')


# A contact valid before DDS discovery must not authorize a later publication.
node.require_bilateral_contact=True
node.contact_confirmation=Mock()
node.contact_confirmation.confirmed.side_effect=[True,False]
node.grasp_command_pub.get_subscription_count.side_effect=[0,1,1]
with patch.object(m.rclpy,'ok',return_value=True),patch.object(m.rclpy,'spin_once'):
    try:m.AutonomousPickPlace.send_grasp_command(node,'attach')
    except RuntimeError as exc:assert 'before publication' in str(exc)
    else:raise AssertionError('Discovery delay bypassed contact freshness')
node.grasp_command_pub.publish.assert_not_called()
assert node.contact_confirmation.confirmed.call_count==2
print('PASS: contact expiring during subscriber discovery cannot authorize attach')


# Two non-antipodal contacts are a chord. Its midpoint misses the sphere center.
from math import dist, sqrt

sphere = BilateralContactConfirmation("sphere", ["left", "right"])
def chord_contact(finger, x):
    y = sqrt(0.015**2 - x*x)
    return NS(collision1=NS(name="sphere::body::surface"),
              collision2=NS(name=f"bluerov2::{finger}::tip"),
              positions=[NS(x=x, y=y, z=0.0)],
              normals=[NS(x=-x/0.015, y=-y/0.015, z=0.0)])

left = chord_contact("left", -0.012)
right = chord_contact("right", 0.012)
# Collision order or normal sign cannot change the accepted sphere center.
right.collision1, right.collision2 = right.collision2, right.collision1
right.normals[0].x *= -1
right.normals[0].y *= -1
residual, center = sphere.estimate_sphere_center([left, right], 0.015)
assert residual < 1e-12 and dist(center, (0, 0, 0)) < 1e-12
assert sphere.estimate_sphere_center([left], 0.015) is None
right.positions[0].z = 0.005
assert sphere.estimate_sphere_center([left, right], 0.015) is None
print("PASS: normal geometry recovers the center from a chord and rejects one-sided or inconsistent geometry")
