import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock
from moveit_msgs.msg import AllowedCollisionMatrix,AllowedCollisionEntry
from ros_gz_interfaces.msg import Contacts,Contact,Entity
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'scripts'))
spec=importlib.util.spec_from_file_location('mission',root/'scripts/autonomous_pick_place.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
acm=AllowedCollisionMatrix(entry_names=['target','finger','obstacle'],entry_values=[
    AllowedCollisionEntry(enabled=[False,True,False]),AllowedCollisionEntry(enabled=[True,False,True]),AllowedCollisionEntry(enabled=[False,True,False])])
n=NS(target_id='target',payload_touch_links=lambda:['finger','newfinger'],planning_scene=lambda:NS(allowed_collision_matrix=acm))
strict=m.AutonomousPickPlace.touch_collision_matrix(n,False)
for link in ['finger','newfinger']:
    i,j=strict.entry_names.index('target'),strict.entry_names.index(link)
    assert not strict.entry_values[i].enabled[j] and not strict.entry_values[j].enabled[i]
assert strict.entry_values[1].enabled[2] and acm.entry_values[0].enabled[1]
allowed=m.AutonomousPickPlace.touch_collision_matrix(n,True)
assert allowed.entry_values[0].enabled[1]
acm.entry_values=[]
try:m.AutonomousPickPlace.touch_collision_matrix(n,False)
except RuntimeError:pass
else:raise AssertionError('Malformed matrix accepted')
n=NS(transport_mode='physical_contact')
try:m.AutonomousPickPlace.validate_alignment_correction(n,.17)
except RuntimeError:pass
else:raise AssertionError('Large corrective chase accepted')
m.AutonomousPickPlace.validate_alignment_correction(n,.01)
n.transport_mode='logical_attach';m.AutonomousPickPlace.validate_alignment_correction(n,.17)
n=NS(target_id='target',approach_guard_active=True,approach_guard_since_ns=1_000_000_000,
     get_clock=lambda:NS(now=lambda:NS(nanoseconds=1_200_000_000)),contact_confirmation=Mock(),fail_physical_contact=Mock())
msg=Contacts();msg.header.stamp.sec=1;msg.header.stamp.nanosec=150_000_000
msg.contacts=[Contact(collision1=Entity(name='target::sphere::collision'),collision2=Entity(name='bluerov2::jaw::root'))]
m.AutonomousPickPlace.on_target_contacts(n,msg)
n.fail_physical_contact.assert_called_once()
n.fail_physical_contact.reset_mock();msg.header.stamp.sec=0
m.AutonomousPickPlace.on_target_contacts(n,msg)
n.fail_physical_contact.assert_not_called()
msg.header.stamp.sec=1;n.approach_guard_active=False
m.AutonomousPickPlace.on_target_contacts(n,msg)
n.fail_physical_contact.assert_not_called()
print('PASS: strict approach ACM preserves unrelated entries; payload permissions restored; malformed ACM and large physical chase rejected; fresh approach contact cancels')

from unittest.mock import call

calls = Mock()
original = object()
fresh = object()
node = NS(handoff_payload_scene=calls.claim, detection_is_fresh=Mock(return_value=False),
          capture_world_detection=Mock(return_value=fresh), update_scene_target=calls.update,
          configure_approach_collisions=calls.collision_permissions, get_logger=lambda: Mock())
assert m.AutonomousPickPlace.prepare_physical_approach_scene(node, original) is fresh
assert calls.mock_calls == [call.claim(True), call.update(fresh), call.collision_permissions(False)]
node.capture_world_detection.assert_called_once_with()
print('PASS: physical approach initializes an owned scene from fresh camera data before enabling movement')
