#!/usr/bin/env python3
"""Check that the real simulation spawns and that every motion authorization is denied."""
import argparse
import json
import time
from pathlib import Path

import rospy
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger
from measure_motion import wait_for


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    args=parser.parse_args()
    rospy.init_node('phase9a_visualization_test')
    assert rospy.get_param('/phase9a/mode')=='visualization'
    assert rospy.get_param('/phase9a/jethexa_disarmed')
    statuses=[]
    subscription=rospy.Subscriber('/phase9a/status',String,lambda m: statuses.append(json.loads(m.data)))
    result=dict(complete=False)
    try:
        wait_for(lambda:statuses and statuses[-1]['health'].get('motion',{}).get('phase')=='idle',
                 42,'supervisor standing')
        result['authorization']={}
        for source in ('manual','navigation','following'):
            response=rospy.ServiceProxy('/motion/authorize_'+source,Trigger)()
            result['authorization'][source]=dict(success=response.success,message=response.message)
            assert not response.success and 'source_disabled' in response.message
        result['isolation']=statuses[-1]['isolated']
        assert result['isolation']
        start=time.monotonic()
        rospy.ServiceProxy('/gazebo/pause_physics',Empty)()
        try:
            wait_for(lambda:statuses[-1]['health'].get('motion',{}).get('latch')=='feedback_fault',
                     4,'feedback latch during physics pause')
            result['paused_feedback_latch_wall_s']=time.monotonic()-start
        finally:
            rospy.ServiceProxy('/gazebo/unpause_physics',Empty)()
        result['authorization_after_fault']=rospy.ServiceProxy('/motion/authorize_manual',Trigger)().success
        assert not result['authorization_after_fault']
        result['complete']=True
    finally:
        subscription.unregister()
        (args.directory/'report.json').write_text(json.dumps(result,indent=2))
        (args.directory/'system-states.json').write_text(json.dumps(statuses,indent=2))


if __name__=='__main__':
    main()
