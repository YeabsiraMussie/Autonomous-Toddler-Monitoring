#!/usr/bin/env python3
"""Verify that an action without a following lease cannot move the reference."""
import json
import time

import actionlib
import rospy
from geometry_msgs.msg import Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_msgs.msg import String

from following import stamped
from measure_motion import wait_for


def main():
    rospy.init_node('following_gate_check')
    if not rospy.get_param('/phase7/enabled',False) or rospy.get_param('/phase6/mode')!='virtual':
        raise RuntimeError('Requires Phase 7 reference only')
    if rospy.has_param('/robot_description'):
        raise RuntimeError('Robot model present')
    command,reason=[],[]
    subs=[
        rospy.Subscriber('/phase6/reference/validated_cmd_vel',Twist,lambda m:command.append(
            (m.linear.x,m.linear.y,m.angular.z))),
        rospy.Subscriber('/phase6/validation/status',String,lambda m:reason.append(json.loads(m.data)['reason'])),
    ]
    client=actionlib.SimpleActionClient('/move_base',MoveBaseAction)
    if not client.wait_for_server(rospy.Duration(10.)):
        raise RuntimeError('move_base action server missing')
    wait_for(lambda:command and reason,8,'guard stream')
    start=len(command)
    client.send_goal(MoveBaseGoal(target_pose=stamped([-.36,.30,0.])))
    try:
        wait_for(lambda:'following_lease_missing' in reason,6,'action denied by the lease gate')
        time.sleep(.70)
        count=len(command)-start
        if count<3 or any(any(v) for v in command[start:]):
            raise RuntimeError('Unexpected nonzero output from unleased goal')
        print(json.dumps(dict(active_unleased_goal_denied=True,action_state=client.get_state(),
                              validated_zero_samples=count,guard_reasons=sorted(set(reason)))))
    finally:
        client.cancel_goal()
        for sub in subs:
            sub.unregister()


if __name__=='__main__':
    main()
