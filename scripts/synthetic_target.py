#!/usr/bin/env python3
"""Labelled synthetic target, controllable from a ROS topic for repeatable tests."""
import json
import math
import threading
import time

import rospy
from std_msgs.msg import String
from geometry_msgs.msg import PointStamped
from toddler_sim.msg import TargetObservation


def main():
    rospy.init_node('synthetic_target')
    lock=threading.Lock()
    state=dict(x=0.,y=.30,vx=0.,vy=0.,confidence=.95,visible=False,metric=True,
               delay=0.,noise=0.,target_id='synthetic-child',intermittent=False,silent=False)
    epoch=[time.monotonic()]
    pub=rospy.Publisher('/phase7/target',TargetObservation,queue_size=1)
    reference=rospy.Publisher('/phase7/synthetic/reference_position',PointStamped,queue_size=1)
    ack=rospy.Publisher('/phase7/synthetic/applied',String,queue_size=2,latch=True)

    def command(msg):
        try:
            entry=json.loads(msg.data)
            if not isinstance(entry,dict) or set(entry)-set(state):
                raise ValueError('Unknown synthetic target field')
            for key,value in entry.items():
                if type(state[key]) is bool and type(value) is not bool:
                    raise ValueError('Expected a boolean for '+key)
                if type(state[key]) is str and type(value) is not str:
                    raise ValueError('Expected a string for '+key)
                if type(state[key]) is float and (type(value) not in (int,float)
                                                 or not math.isfinite(value) or abs(value)>20.):
                    raise ValueError('Numeric value outside fixture range')
            if entry.get('delay',0)<0 or entry.get('noise',0)<0:
                raise ValueError('Delay and noise must be positive')
        except (TypeError,ValueError) as error:
            rospy.logwarn('Rejected synthetic control: %s',error)
            return
        with lock:
            elapsed=time.monotonic()-epoch[0]
            state.update(x=state['x']+state['vx']*elapsed,y=state['y']+state['vy']*elapsed)
            state.update(entry)
            epoch[0]=time.monotonic()
        ack.publish(msg)

    sub=rospy.Subscriber('/phase7/synthetic/target_control',String,command,queue_size=1)
    index=0
    while not rospy.is_shutdown():
        with lock:
            value=state.copy()
            elapsed=time.monotonic()-epoch[0]
        msg=TargetObservation()
        msg.header.stamp=rospy.Time.now()-rospy.Duration(value['delay'])
        msg.header.frame_id='phase7_synthetic_sensor'
        msg.target_id=value['target_id']
        msg.synthetic=True
        msg.confidence=value['confidence']
        msg.visible=value['visible'] and (not value['intermittent'] or index%4!=0)
        msg.has_metric_position=value['metric']
        msg.has_image_roi=not value['metric']
        msg.image_roi.width,msg.image_roi.height=40,80
        msg.metric_position.header.frame_id='map'
        msg.metric_position.header.stamp=msg.header.stamp
        ideal=PointStamped()
        ideal.header.stamp=rospy.Time.now()
        ideal.header.frame_id='map'
        ideal.point.x=value['x']+value['vx']*elapsed
        ideal.point.y=value['y']+value['vy']*elapsed
        reference.publish(ideal)
        msg.metric_position.point.x=ideal.point.x+value['noise']*math.sin(index*1.7)
        msg.metric_position.point.y=ideal.point.y+value['noise']*math.cos(index*1.3)
        msg.position_sigma_m=.02+value['noise']
        if not value['silent']:
            pub.publish(msg)
        index+=1
        time.sleep(.10)
    sub.unregister()


if __name__=='__main__':
    main()
