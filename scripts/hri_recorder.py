#!/usr/bin/env python3
"""Local ROS event consumer with no notification delivery or audio capture."""
import json
from pathlib import Path
import threading
import time

import rospy
from std_msgs.msg import String
from toddler_sim.msg import CaregiverEvent, InteractionRequest, SpeechIntent, SpeechPlayback


def fields(msg):
    if hasattr(msg,'to_sec'):
        return msg.to_sec()
    if hasattr(msg,'__slots__'):
        return {k:fields(getattr(msg,k)) for k in msg.__slots__}
    return msg


def main():
    rospy.init_node('hri_recorder')
    path=Path(rospy.get_param('~output'))/'interactions.jsonl'
    path.parent.mkdir(parents=True,exist_ok=True)
    lock=threading.Lock()
    with path.open('a',buffering=1) as output:
        def record(msg,topic):
            data=fields(msg)
            if topic in ('asr','status'):
                try:
                    data=json.loads(data['data'])
                except ValueError:
                    return
            with lock:
                output.write(json.dumps(dict(topic=topic,wall=time.monotonic(),stamp=rospy.get_time(),
                                             data=data))+'\n')
        topics=[('/hri/status','status',String),('/hri/asr/status','asr',String),
                ('/hri/playback','playback',SpeechPlayback),('/hri/intent','intent',SpeechIntent),
                ('/hri/request','request',InteractionRequest),('/hri/caregiver','caregiver',CaregiverEvent)]
        subs=[rospy.Subscriber(topic,t,record,label,queue_size=50) for topic,label,t in topics]
        rospy.spin()
        for sub in subs:
            sub.unregister()


if __name__=='__main__':
    main()
