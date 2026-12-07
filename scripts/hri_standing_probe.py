#!/usr/bin/env python3
"""Measure a stationary Gazebo observation window under HRI load."""
import json
from pathlib import Path
import sys
import time

import rospy
from std_msgs.msg import String

from hri_trial import Trial
from measure_motion import wait_for


def main():
    out=Path(sys.argv[1])
    enabled=sys.argv[2]=='true'
    rospy.init_node('hri_standing_probe')
    status=[]
    sub=rospy.Subscriber('/motion/status',String,lambda m:status.append(json.loads(m.data)))
    trial=Trial(out)
    wait_for(lambda:status and status[-1]['phase']=='idle' and rospy.get_param('/use_sim_time',False),
             50,'disarmed Gazebo simulation')
    if enabled:
        trial.ready()
    trial.graph(enabled)
    observed_from=len(status)-1
    w,s=time.monotonic(),rospy.get_time()
    trial.report('gazebo-greeting','greeting',1)
    time.sleep(2.)
    trial.report('gazebo-synthetic-hazard')
    time.sleep(6.)
    dur=time.monotonic()-w
    ros=rospy.get_time()-s
    result=dict(wall_s=dur,sim_s=ros,rtf=ros/dur,hri=enabled,status=status,measured_status=status[observed_from:],
                complete=all(r['phase']=='idle' and not r['source'] and not r['latch'] for r in status[observed_from:]))
    (out/'report.json').write_text(json.dumps(result,indent=2)+'\n')
    trial.save()
    sub.unregister()
    if not result['complete']:
        raise RuntimeError('The supervisor left disarmed idle')


if __name__=='__main__':
    main()
