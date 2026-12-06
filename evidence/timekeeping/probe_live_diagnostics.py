#!/usr/bin/env python3
"""Exercise diagnostics while disarmed by briefly pausing the isolated simulation."""
import json
import time

import rospy
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger


def status():
    return json.loads(rospy.wait_for_message('/motion/status',String,timeout=5).data)


def run():
    rospy.init_node('timekeeping_diagnostic_probe')
    if not rospy.get_param('/use_sim_time',False):
        raise RuntimeError('Simulation time is required')
    deadline = time.monotonic()+20
    while time.monotonic() < deadline:
        state = status()
        if state['phase']=='idle' and not state['source'] and not state['latch']:
            break
        time.sleep(.15)
    else:
        raise RuntimeError('Never reached healthy disarmed idle')
    denied = rospy.ServiceProxy('/motion/authorize_navigation',Trigger)()
    assert not denied.success
    disabled = json.loads(denied.message)
    assert 'source_disabled' in disabled['reasons']
    pause = rospy.ServiceProxy('/gazebo/pause_physics',Empty)
    unpause = rospy.ServiceProxy('/gazebo/unpause_physics',Empty)
    pause()
    try:
        time.sleep(1.1)
        fault = status()
        assert fault['latch']=='feedback_fault' and fault['source'] is None
        detail = fault['fault_detail']
        assert detail['first_failed_check'] in ('joint_feedback','body_feedback','clock')
        assert detail['freshness'][detail['first_failed_check']]['age_wall_s']>=.75
        denied = rospy.ServiceProxy('/motion/authorize_manual',Trigger)()
        assert not denied.success
        latched = json.loads(denied.message)
        assert 'latch_feedback_fault' in latched['reasons']
        assert latched['latched_fault_detail']==detail
    finally:
        unpause()
    print(json.dumps(dict(passed=True, deliberate_disarmed_pause=True,
                          initial=state, fault=fault, disabled_source_denial=disabled,
                          latched_manual_denial=latched),indent=2,sort_keys=True))


if __name__ == '__main__':
    run()
