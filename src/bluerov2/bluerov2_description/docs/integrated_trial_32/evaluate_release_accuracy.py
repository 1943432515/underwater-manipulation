"""Evaluate the full physical release window against the 6 mm acceptance threshold."""
import argparse
import json
import math
from pathlib import Path

from analyze_physical_handoff import analyze

def evaluate(root, tolerance):
    run = json.loads((root/'run.json').read_text())
    observed = analyze(root)
    result = {'workflow_status':run['status'], 'tolerance_m':tolerance,
              'transport_bilateral_samples':observed['transport_bilateral_unique_stamps'],
              'gazebo_attached_events_observed':observed['gazebo_attached_events'],
              'release_accuracy_pass':False}
    if run['status'] != 'workflow_completed':
        return result
    truth = json.loads((root/'truth.json').read_text())
    audit = json.loads((root/'scene_audit.json').read_text())
    goal = truth['goal_base_m']
    points = sorted((row['after_detach_wall_s'], row['object_in_base_m'])
                    for row in truth['samples']
                    if row['after_detach_wall_s'] >= 0
                    and all(math.isfinite(v) for v in row['object_in_base_m']))
    samples = [(t,math.dist(point,goal)) for t,point in points if t <= 2.0]
    before = next(((t,p) for t,p in reversed(points) if t <= 2.0),None)
    after = next(((t,p) for t,p in points if t >= 2.0),None)
    error_at_two = None
    if before is not None and after is not None and after[0] - before[0] <= .15:
        duration = after[0] - before[0]
        fraction = (2.0-before[0])/duration if duration else 0.0
        at_two = [a + fraction*(b-a) for a,b in zip(before[1],after[1])]
        error_at_two = math.dist(at_two,goal)
    scene_ok = not audit['attached_object_ids'] and 'carry_sphere_test' in audit['world_object_ids']
    sample_times = [t for t, _ in samples]
    if after is not None:
        sample_times.append(after[0])
    max_gap = max((b - a for a, b in zip(sample_times, sample_times[1:])), default=None)
    coverage_ok = bool(samples and samples[0][0] <= .1 and error_at_two is not None
                       and max_gap is not None and max_gap <= .15)
    result.update(scene_ok=scene_ok, coverage_ok=coverage_ok, samples=len(samples),
                  max_sample_gap_s=max_gap, error_at_two_seconds_m=error_at_two,
                  two_second_bracket_s=[before[0], after[0]] if before is not None and after is not None else None)
    if samples:
        result.update(first_sample=list(samples[0]), last_sample=list(samples[-1]),
                      max_error_m=max([error for _,error in samples] + ([error_at_two] if error_at_two is not None else [])))
    result['release_accuracy_pass'] = bool(
        scene_ok and coverage_ok and truth.get('observed_transport_and_release')
        and result['transport_bilateral_samples'] > 0
        and result['gazebo_attached_events_observed'] == 0
        and result['max_error_m'] <= tolerance)
    return result

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial',type=Path)
    parser.add_argument('--tolerance-m',type=float,default=.006)
    args=parser.parse_args()
    if not math.isfinite(args.tolerance_m) or args.tolerance_m <= 0:
        parser.error('Tolerance must be finite and positive')
    print(json.dumps(evaluate(args.trial,args.tolerance_m),indent=2))
