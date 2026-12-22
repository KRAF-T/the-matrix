#!/usr/bin/env python3
"""Summarize supervisor-only sampled stack state in one completed SDK match."""
import argparse
import json
import math
from pathlib import Path


def analyze(directory):
    config = json.loads((directory/'supervisor.json').read_text())
    sensors = json.loads(Path(config['sensor_config']).read_text())['simulation']
    events = []
    for line in (directory / 'supervisor.out').read_text(errors='replace').splitlines():
        try: events.append(json.loads(line))
        except json.JSONDecodeError: pass
    ended = next((x for x in events if x.get('event') == 'lifecycle' and x.get('lifecycle') == 'ended'), None)
    score = next((x for x in events if x.get('event') == 'score'), None)
    if not ended or ended.get('end_reason') != 'duration_elapsed' or abs(ended.get('time',0)-100) > 1e-6 or not score:
        raise ValueError('supervised match did not finish normally with score')
    frames = [json.loads(line) for line in (directory/'truth.jsonl').read_text().splitlines()]
    if len(frames) < 3 or any(len(f.get('stones', [])) != 30 for f in frames):
        raise ValueError('missing supervisor-only stack observations')
    times=[f['time_s'] for f in frames]
    if any(b <= a for a,b in zip(times,times[1:])):raise ValueError('non-monotonic sample times')
    held = {i for f in frames for i,stone in enumerate(f['stones']) if stone['held_yellow']}
    if len(held) != 1:raise ValueError('yellow did not grip exactly one observed stone')
    index=held.pop()
    if index % 3 or index+2 >= 30:raise ValueError('held stone is not the bottom of an initial stack')
    relevant=[f for f in frames if f['stones'][index]['held_yellow']]
    first=relevant[0]
    initial=[]
    for j in (1,2):
        a=first['stones'][index]['position_m'];b=first['stones'][index+j]['position_m']
        initial.append((b[0]-a[0], b[2]-a[2]))
    separated=None; before_separation=None; lower_than_field=None; previous_time=None; max_displacement=0.
    for f in relevant:
        a=f['stones'][index]['position_m']
        for j in (1,2):
            b=f['stones'][index+j]['position_m']; dx,dz=initial[j-1]
            displacement=math.hypot((b[0]-a[0])-dx,(b[2]-a[2])-dz)
            max_displacement=max(max_displacement,displacement)
            if displacement>.05 and separated is None:
                separated=f['time_s']
                before_separation=previous_time
            if b[1]<0 and lower_than_field is None:lower_than_field=f['time_s']
        previous_time=f['time_s']
    statuses=[json.loads(line) for line in (directory/'yellow.jsonl').read_text().splitlines()]
    final_positions = [frames[-1]['stones'][index+j]['position_m'] for j in range(3)]
    final_distances = [math.hypot(final_positions[j][0]-final_positions[0][0],
                                  final_positions[j][2]-final_positions[0][2]) for j in (1,2)]
    path=sum(math.hypot(b['yellow_godot'][0]-a['yellow_godot'][0],b['yellow_godot'][1]-a['yellow_godot'][1]) for a,b in zip(relevant,relevant[1:]))
    turning=sum(abs(math.atan2(math.sin(b['yellow_godot'][2]-a['yellow_godot'][2]),math.cos(b['yellow_godot'][2]-a['yellow_godot'][2]))) for a,b in zip(relevant,relevant[1:]))
    staged=any(arg.startswith('--camera-benchmark-robot-pose=') for arg in config.get('godot_args',[]))
    autonomous=any('carton_autonomous_controller.py' in arg or 'carton_autonomous_range_scan.py' in arg for arg in config['yellow'])
    return {'match_end_s':ended['time'],'end_reason':ended['end_reason'],
            'partial_score':{'yellow':score['yellow'],'blue':score['blue']},
            'captured_stone_index':index,'first_sampled_holding_s':first['time_s'],
            'last_sampled_time_s':times[-1],'sample_count':len(times),
            'max_sample_gap_s':max(b-a for a,b in zip(times,times[1:])),
            'first_sampled_relative_displacement_over_50mm_s':separated,
            'previous_sample_before_50mm_s':before_separation,
            'first_sampled_above_carton_below_table_height_s':lower_than_field,
            'upper_cartons_never_frozen_in_samples':all(not f['stones'][index+j]['frozen'] for f in relevant for j in (1,2)),
            'last_recorded_gripper_holding':statuses[-1]['holding'],
            'last_sample_upper_distance_from_bottom_m':final_distances,
            'last_sample_carton_positions_m':final_positions,
            'sampled_carry_path_m':path,'sampled_carry_rotation_rad':turning,
            'max_sampled_upper_relative_displacement_m':max_displacement,
            'initial_pose_staged':staged,'autonomous_odometry_range_controller':autonomous,
            'encoders_enabled':sensors.get('encoders_enabled',True),
            'limitations':(['staged initial robot pose'] if staged else ['nominal starting pose and known field map'])+
                          ([f"{sensors.get('dynamics_profile','unknown')} dynamics; range model is simplified; no vision"] if autonomous else ['open-loop controllers; sensors disabled'])+[
                           'supervisor samples are sparse, not first-passage times',
                           'no floor outside table; negative heights after leaving it are nonphysical',
                           'friction, gripper strength and carton deformation uncalibrated']}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);a=p.parse_args()
    result=analyze(a.directory)
    (a.directory/'analysis.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))

if __name__ == '__main__':main()
