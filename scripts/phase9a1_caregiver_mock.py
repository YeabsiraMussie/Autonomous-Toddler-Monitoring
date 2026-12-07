#!/usr/bin/env python3
"""Acknowledge synthetic local receipt once per event ID, with no motion authority."""
import argparse
from collections import OrderedDict
import json
from pathlib import Path

import rospy
from std_msgs.msg import Header
from toddler_sim.msg import CaregiverAcknowledgement, CaregiverSnapshot


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log',type=Path)
    args=parser.parse_args()
    rospy.init_node('phase9a1_caregiver_mock')
    if not rospy.get_param('/phase9a/jethexa_disarmed',False):
        raise RuntimeError('This mock requires the disarmed integration environment')
    pub=rospy.Publisher('/phase9a1/mock/ack',CaregiverAcknowledgement,queue_size=4)
    seen=OrderedDict()
    with args.log.open('x',buffering=1) as stream:
        def receive(snapshot):
            event=snapshot.event
            if not event.synthetic or not event.id:
                return
            print(json.dumps(dict(id=event.id,kind=event.event_type,stamp=rospy.get_time(),
                                  outcome=event.playback_outcome,synthetic=True,
                                  human_acknowledged=False)),file=stream)
            if event.id in seen:
                return
            seen[event.id]=True
            if len(seen)>256:
                seen.popitem(last=False)
            pub.publish(CaregiverAcknowledgement(header=Header(stamp=rospy.Time.now()),
                event_id=event.id,consumer_id='phase9a1-local-mock',synthetic=True,outcome='received_by_mock'))
        sub=rospy.Subscriber('/phase9a/caregiver',CaregiverSnapshot,receive,queue_size=30)
        rospy.spin()
        sub.unregister()


if __name__=='__main__':
    main()
