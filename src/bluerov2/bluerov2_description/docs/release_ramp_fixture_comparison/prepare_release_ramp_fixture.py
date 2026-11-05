from pathlib import Path
base = Path(__file__).resolve().parent
s = (base/'run_jaw_contact_fixture05.py').read_text(encoding='utf-8-sig')
s = s.replace("output/jaw_contact_fixture_05", "output/release_ramp_fixture_01")
s = s.replace('for offset in [.185]:', '''for index, duration in enumerate([0.0, 0.8, 0.8, 0.0], 1):
        offset = .185
        prefix = f"fixture_{index}"
        n.physical_release_ramp_seconds = duration''')
for phase in ('prepare','open','closing','reopen'):
    s = s.replace("f'{offset}_"+phase+"'", "f'{prefix}_"+phase+"'")
s = s.replace("row={'center_in_m1':[0,0,offset],'spawn_world_xyz':xyz}", "row={'fixture':index,'ramp_sim_s':duration,'center_in_m1':[0,0,offset],'spawn_world_xyz':xyz}")
old = '''        phase=f'{prefix}_reopen';jaw(.35);spin(2)
        row['target_after_reopen']=truth'''
new = '''        phase=f'{prefix}_reopen'
        row['release_start_sim_ns'] = n.get_clock().now().nanoseconds
        n.open_physical_release_jaws()
        n.wait_for_gripper(n.jaw_open_angle)
        row['open_observed_sim_ns'] = n.get_clock().now().nanoseconds
        stop = row['open_observed_sim_ns'] + 1_500_000_000
        wall_deadline = time.monotonic() + 15
        while n.get_clock().now().nanoseconds < stop:
            if time.monotonic() >= wall_deadline:
                raise RuntimeError("Simulation clock did not reach release observation horizon")
            spin(.05)
        row['target_after_reopen']=truth'''
assert old in s
s = s.replace(old,new)
(base/'run_release_ramp_fixture01.py').write_text(s)
