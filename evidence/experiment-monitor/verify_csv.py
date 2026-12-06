#!/usr/bin/env python3
"""Independently recalculate the recorded motion results from the raw CSV streams."""
import argparse
from bisect import bisect_left
from collections import defaultdict, deque
import csv
import json
import math
from pathlib import Path


def read(path,name):
    with (path/(name+'.csv')).open() as file:
        return list(csv.DictReader(file))


def number(row,key):
    return float(row[key])


def near(actual,expected):
    assert math.isclose(actual,expected,rel_tol=1e-8,abs_tol=1e-9),(actual,expected)


def angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def step(a,b):
    return math.hypot(*(number(b,k)-number(a,k) for k in ('x_m','y_m')))


def verify(directory):
    report=json.loads((directory/'report.json').read_text())
    assert report['verdict']=='PASS' and not report['faults'],report.get('failure')
    events,results=report['events'],report['results']
    command=events['command_start']
    cancel=events['cancellation_request']
    end=events['observation_end']
    ground=read(directory,'ground_truth')
    joints=read(directory,'joint_velocity')
    commands=read(directory,'commands')
    assert commands
    for sent in commands:
        for k,v in report['configuration']['command'].items():
            near(number(sent,k),v)
    assert all(number(b,'stamp_sim_s')>number(a,'stamp_sim_s') for a,b in zip(commands,commands[1:]))
    walls=lambda rows,a,b:[r for r in rows if a<=number(r,'wall_s')<=b]
    before=lambda rows,at:next(r for r in reversed(rows) if number(r,'wall_s')<=at)
    origin=before(ground,command['wall_s'])
    movement=walls(ground,command['wall_s'],end['wall_s'])
    path=[origin]+movement
    total=sum(step(a,b) for a,b in zip(path,path[1:]))
    near(total,results['total_distance_m'])
    near(total,number(read(directory,'distance')[-1],'cumulative_distance_m'))

    onset=next(r for r in movement if step(origin,r)>=.005
               or abs(angle(number(r,'yaw_rad')-number(origin,'yaw_rad')))>=.02)
    near(number(onset,'wall_s')-command['wall_s'],results['response_wall_s'])
    near(number(onset,'sim_s')-command['sim_s'],results['response_sim_s'])
    active=walls(ground,command['wall_s'],cancel['wall_s'])
    speeds=[math.hypot(number(r,'vx_m_s'),number(r,'vy_m_s')) for r in active]
    times=[number(r,'stamp_sim_s') for r in active]
    mean=sum((y-x)*(u+v)/2 for x,y,u,v in zip(times,times[1:],speeds,speeds[1:]))/(times[-1]-times[0])
    near(mean,results['mean_planar_m_s'])
    near(max(speeds),results['peak_planar_m_s'])

    stops=walls(ground,cancel['wall_s'],end['wall_s'])
    joint_stops=walls(joints,cancel['wall_s'],end['wall_s'])
    names=[key for key in joints[0] if key not in ('wall_s','sim_s','stamp_sim_s')]
    assert len(names)==18
    moving=[r for r in stops
            if math.hypot(number(r,'vx_m_s'),number(r,'vy_m_s'))>=.02
            or number(r,'angular_speed_rad_s')>=.10]
    moving += [r for r in joint_stops if max(abs(number(r,key)) for key in names)>=.10]
    cutoff=max([cancel['wall_s']]+[number(r,'wall_s') for r in moving])
    stationary=next(r for r in stops if number(r,'wall_s')>cutoff)
    near(number(stationary,'wall_s')-cancel['wall_s'],results['stop_wall_s'])
    near(number(stationary,'sim_s')-cancel['sim_s'],results['stop_sim_s'])
    stop_path=[before(path,cancel['wall_s'])]+walls(stops,cancel['wall_s'],number(stationary,'wall_s'))
    near(sum(step(a,b) for a,b in zip(stop_path,stop_path[1:])),results['stop_path_m'])
    assert min(number(stops[-1],'sim_s'),number(joint_stops[-1],'sim_s'))-number(stationary,'sim_s')>=.5
    for name in names:
        near(max(abs(number(r,name)) for r in joint_stops),
             results['joint_peak_speed_during_stop_rad_s'][name])
    confirmation=events['supervisor_stop_confirmed']
    status=[json.loads(r['details_json']) for r in read(directory,'status')]
    assert any(r['wall']==confirmation['wall_s'] and r['phase']=='idle' and not r['latch']
               for r in status)
    assert results['standing_confirmed']

    aligned=read(directory,'odometry_comparison')
    for r in aligned:
        x,y=(number(r,'estimated_'+k)-number(r,'actual_'+k) for k in ('x_m','y_m'))
        near(math.hypot(x,y),number(r,'position_error_m'))
    raw={number(r,'stamp_sim_s'):r for r in read(directory,'raw_odometry')}
    stamps=sorted(raw)
    g=defaultdict(deque)
    for sample in ground:
        g[number(sample,'stamp_sim_s')].append(sample)
    def yaw(t):
        if t in raw:
            return number(raw[t],'yaw_rad')
        i=bisect_left(stamps,t)
        a,b=stamps[i-1:i+1]
        assert b-a<=.20
        x,y=number(raw[a],'yaw_rad'),number(raw[b],'yaw_rad')
        return x+angle(y-x)*(t-a)/(b-a)
    t0=number(aligned[0],'stamp_sim_s')
    yaw_origin=number(g[t0][0],'yaw_rad')-yaw(t0)
    for r in aligned:
        t=number(r,'stamp_sim_s')
        actual=g[t].popleft()
        near(number(actual,'x_m'),number(r,'actual_x_m'))
        near(number(actual,'y_m'),number(r,'actual_y_m'))
        near(angle(yaw(t)+yaw_origin-number(actual,'yaw_rad')),number(r,'yaw_error_rad'))
    near(max(number(r,'position_error_m') for r in aligned),results['peak_position_error_m'])
    near(max(abs(number(r,'yaw_error_rad')) for r in aligned),results['peak_absolute_yaw_error_rad'])
    plots=list(directory.glob('*.png'))
    assert len(plots)==7 and all(p.read_bytes()[:8]==b'\x89PNG\r\n\x1a\n' for p in plots)
    overhead=report['overhead']
    near(100*overhead['recording_process_cpu_s']/overhead['recording_wall_s'],
         overhead['recording_cpu_pct_one_core'])
    print('{}: pose path, onset, speed, stop/hold, joint maxima, odometry errors, PNGs and CPU verified'
          .format(directory.name))


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('directories',nargs='+',type=Path)
    for item in cli.parse_args().directories:
        verify(item)
