#!/usr/bin/env python3
"""Offline boundary and reporting checks against the pre-change supervisor."""
import json
from collections import Counter
from pathlib import Path
import runpy
import subprocess
import sys
import threading
from types import SimpleNamespace as Item
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'scripts'))
CURRENT = runpy.run_path(str(ROOT/'scripts'/'motion_supervisor.py'))
OLD = {'__name__': 'baseline'}
exec(subprocess.check_output(['git','-C',str(ROOT),'show',
                              'c012a42:scripts/motion_supervisor.py']), OLD)
LEGS = CURRENT['LEG_NAMES']
rospy = CURRENT['rospy']
seconds = CURRENT['time']


def fixture(module, **changes):
    supervisor = module['Supervisor'].__new__(module['Supervisor'])
    output = []
    supervisor.__dict__.update(
        lock=threading.RLock(), enabled={'manual'}, phase='idle', source=None,
        owner=None, latch=None, reason='startup', last_status=None,
        timeout=.5, feedback_timeout=.75, controller_timeout=1.5, settle=.5,
        stop_timeout=4, phase_sim=9, feedback_wall=99.9, body_wall=99.9,
        controllers_wall=99.9, clock_wall=99.9, clock_sim=10,
        joints_not_still=9, body_not_still=9, fault_detail=None,
        last_joint_stamp=None, last_joint_rejection=None, last_body_rejection=None,
        last_command_stamp_rejection=None, timestamp_rejections=Counter(), controller_issue=None,
        last_joint_posture=None, last_body_posture=None, targets={n:0 for n in LEGS},
        controller=Item(loop_thread=Item(is_alive=lambda: True)),
        status_pub=Item(publish=lambda message:output.append(json.loads(message))))
    supervisor.__dict__.update(changes)
    return supervisor, output


def main():
    connections = {name:Item(get_num_connections=lambda:1) for name in LEGS}
    with patch.object(CURRENT['x_joint_control'],'topics',connections),          patch.object(rospy,'get_time',return_value=10),          patch.object(seconds,'monotonic',return_value=100):
        scenarios = [
            {}, {'feedback_wall':99.25}, {'feedback_wall':99.251}, {'body_wall':99.25},
            {'clock_wall':99.25}, {'controllers_wall':98.5}, {'controllers_wall':98.501},
            {'joints_not_still':9.5}, {'joints_not_still':9.501},
            {'body_not_still':9.501}, {'latch':'feedback_fault'},
            {'source':'manual'}, {'phase':'startup'},
            {'controller':Item(loop_thread=Item(is_alive=lambda:False))},
        ]
        for scenario in scenarios:
            old, _ = fixture(OLD, **scenario)
            new, _ = fixture(CURRENT, **scenario)
            assert old.healthy(100)==new.healthy(100),scenario
            assert old.standing_ready(10)==new.standing_ready(10),scenario
            for source in ('manual','navigation'):
                old, _ = fixture(OLD, **scenario)
                new, _ = fixture(CURRENT, **scenario)
                assert old.authorize(source).success==new.authorize(source).success,(scenario,source)
        name = sorted(LEGS)[0]
        with patch.object(connections[name],'get_num_connections',return_value=0):
            old, _ = fixture(OLD)
            new, _ = fixture(CURRENT)
            assert old.healthy(100)==new.healthy(100)==False
            why = json.loads(new.authorize('manual').message)
            assert why['failed_checks']==['joint_connections'] and why['missing_connections']==[name]
        new, output = fixture(CURRENT, body_wall=99.25, feedback_wall=99.24)
        new.tick()
        new.tick()
        assert len(output)==1 and output[0]['latch']=='feedback_fault'
        detail = output[0]['fault_detail']
        assert detail['first_failed_check']=='joint_feedback'
        assert detail['failed_checks']==['joint_feedback','body_feedback']
        assert detail['freshness']['body_feedback']==dict(age_wall_s=.75,limit_wall_s=.75)
        denial = json.loads(new.authorize('manual').message)
        assert 'latch_feedback_fault' in denial['reasons']
        assert denial['latched_fault_detail']==detail
        posture, _ = fixture(CURRENT, joints_not_still=9.75)
        denial = json.loads(posture.authorize('manual').message)
        assert denial['reasons']==['standing_not_confirmed']
        assert denial['standing']['joint_still_sim_s']==.25
        names = sorted(LEGS)
        joint = Item(_connection_header={'callerid':'/gazebo'}, name=names[1:],
                     position=[0]*18, velocity=[0]*18, header=Item(stamp=rospy.Time.from_sec(10.01)))
        posture.feedback(joint)
        assert posture.last_joint_rejection['missing_joints']==[name]
        joint.name=names
        posture.feedback(joint)
        assert posture.last_joint_rejection['reason']=='future_stamp'
        assert posture.feedback_wall==99.9
        joint.header.stamp=rospy.Time.from_sec(9.24)
        posture.feedback(joint)
        assert posture.last_joint_rejection['reason']=='stale_stamp'
        joint.header.stamp=rospy.Time.from_sec(9.25)
        posture.feedback(joint)
        assert posture.feedback_wall==100
        assert posture.timestamp_rejections == {'joint_future_stamp':1,'joint_stale_stamp':1}

        selected, _ = fixture(CURRENT, source='manual', command_sim=9.9, command_wall=99.9)
        selected.command(Item(header=Item(stamp=rospy.Time.from_sec(9.8))),'manual')
        assert selected.last_command_stamp_rejection['reason']=='non_increasing_stamp'
        assert selected.timestamp_rejections == {'command_non_increasing_stamp':1}
        poll, _ = fixture(CURRENT)
        controllers = [Item(name=c,state='running') for c in CURRENT['CONTROLLERS']
                       if c != 'joint_state_controller']
        stopped = next(i for i in controllers if i.name==name+'_position_controller')
        stopped.state='stopped'
        with patch.object(rospy,'ServiceProxy',return_value=lambda:Item(controller=controllers)),              patch.object(rospy,'is_shutdown',side_effect=[False,True]),              patch.object(seconds,'sleep'):
            poll.poll_controllers()
        assert poll.controllers_wall==0
        assert poll.controller_issue==dict(missing=['joint_state_controller'],
                                           not_running={stopped.name:'stopped'})

    print('Baseline decisions matched across 14 gate scenarios and disconnected transport.')
    print('Fault transition, authorization denial, joint acceptance boundaries, and controller details passed.')


if __name__ == '__main__':
    main()
