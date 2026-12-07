#!/usr/bin/env python3
"""Exercise Phase 9A adapter and caregiver contracts with synthetic inputs."""
import argparse
import json
from pathlib import Path
import time

from geometry_msgs.msg import Twist
from move_base_msgs.msg import MoveBaseActionGoal
import rospy
from std_msgs.msg import Header, String
from toddler_sim.msg import (CaregiverAcknowledgement, CaregiverSnapshot, MonitoringEvent,
                             PerceptionHealth, TargetObservation)

from measure_motion import wait_for


class Fixture:
    def __init__(self, output):
        self.output=output
        self.status, self.forwarded, self.events, self.acks, self.goals, self.moving = [], [], [], [], [], []
        self.subs=[
            rospy.Subscriber('/phase9a/perception/status',String,lambda m:self.status.append(json.loads(m.data))),
            rospy.Subscriber('/phase7/target',TargetObservation,self.forwarded.append),
            rospy.Subscriber('/phase9a/caregiver',CaregiverSnapshot,self.events.append),
            rospy.Subscriber('/phase9a1/mock/ack',CaregiverAcknowledgement,self.acks.append),
            rospy.Subscriber('/move_base/goal',MoveBaseActionGoal,self.goals.append),
            rospy.Subscriber('/phase6/reference/validated_cmd_vel',Twist,self.command),
        ]
        self.target=rospy.Publisher('/phase9a/perception/target',TargetObservation,queue_size=3)
        self.health=rospy.Publisher('/phase9a/perception/health',PerceptionHealth,queue_size=3)
        self.event=rospy.Publisher('/phase9a/perception/event',MonitoringEvent,queue_size=3)
        self.cases=[]

    def command(self,msg):
        if msg.linear.x or msg.linear.y or msg.angular.z:
            self.moving.append(rospy.get_time())

    def observation(self,age=0.):
        stamp=rospy.Time.now()-rospy.Duration(age)
        msg=TargetObservation(header=Header(stamp=stamp,frame_id='test_camera'),
            target_id='synthetic-child',synthetic=True,visible=True,confidence=.98,
            has_metric_position=True,position_sigma_m=.03,has_image_roi=True)
        msg.metric_position.header=Header(stamp=stamp,frame_id='map')
        msg.metric_position.point.x=1.
        msg.image_roi.width=60
        msg.image_roi.height=120
        return msg

    def health_sample(self,healthy=True,age=0.):
        msg=PerceptionHealth(header=Header(stamp=rospy.Time.now()-rospy.Duration(age)),
                             source='phase9a1_fixture',synthetic=True,healthy=healthy)
        self.health.publish(msg)

    def target_case(self,name,expected,alter=lambda _:None,age=0.,healthy=True,replay=None):
        self.health_sample(healthy)
        time.sleep(.08)
        msg=self.observation(age) if replay is None else replay
        alter(msg)
        before=len(self.status)
        forwarded=len(self.forwarded)
        self.target.publish(msg)
        try:
            wait_for(lambda:any(row['outcome']==expected for row in self.status[before:]),2,name)
            if expected=='synthetic_metric_forwarded':
                wait_for(lambda:len(self.forwarded)==forwarded+1,2,'forwarded '+name)
            else:
                time.sleep(.12)
                assert len(self.forwarded)==forwarded
            self.cases.append(dict(case=name,expected=expected,complete=True))
        except Exception as exc:
            self.cases.append(dict(case=name,expected=expected,complete=False,error=repr(exc)))
        return msg

    def run(self):
        wait_for(lambda:all(p.get_num_connections() for p in (self.target,self.health,self.event))
                 and self.status,12,'fixture graph')
        self.target_case('valid','synthetic_metric_forwarded')
        self.target_case('missing_source_frame','invalid_target',lambda m:setattr(m.header,'frame_id',''))
        self.target_case('invalid_number','invalid_metric',lambda m:setattr(m.metric_position.point,'x',float('nan')))
        self.target_case('wrong_coordinate_frame','invalid_metric',lambda m:setattr(m.metric_position.header,'frame_id','odom'))
        self.target_case('unresolved_camera_tf','invalid_metric',
                         lambda m:setattr(m.metric_position.header,'frame_id','nonexistent_camera'))
        self.target_case('stale','invalid_target',age=1.)
        self.target_case('future','invalid_target',age=-1.)
        self.target_case('nonfinite_confidence','invalid_target',lambda m:setattr(m,'confidence',float('nan')))
        self.target_case('confidence','invalid_target',lambda m:setattr(m,'confidence',.4))
        self.target_case('different_id','invalid_target',lambda m:setattr(m,'target_id','another-track'))
        original=self.target_case('valid_reacquisition','synthetic_metric_forwarded')
        self.target_case('same_stamp_conflict','invalid_target',
                         lambda m:setattr(m.metric_position.point,'x',2.),replay=original)
        self.target_case('identity_switch','invalid_target',lambda m:setattr(m,'target_id','replacement'))
        self.target_case('intermittent_visibility','target_not_visible',lambda m:setattr(m,'visible',False))
        self.target_case('image_only','image_only',lambda m:setattr(m,'has_metric_position',False))
        def missing_metric_and_roi(msg):
            msg.has_metric_position=False
            msg.has_image_roi=False
        self.target_case('neither_roi_nor_metric','invalid_image_roi',missing_metric_and_roi)
        self.target_case('position_uncertainty','invalid_metric',lambda m:setattr(m,'position_sigma_m',.5))
        self.target_case('unhealthy_perception','invalid_target',healthy=False)
        self.target_case('negative_health_recovery','synthetic_metric_forwarded')
        assert not self.goals and not self.moving

        wait_for(lambda:'/phase9a1_caregiver_mock' in self.connected_receivers(),5,'mock consumer')
        hazard=MonitoringEvent(header=Header(stamp=rospy.Time.now()),id='handover-hazard',
                               event_type='hazard',hazard_type='synthetic_floor_hazard',
                               confidence=.99,severity=3,synthetic=True)
        self.event.publish(hazard)
        wait_for(lambda:any(r.event.id==hazard.id for r in self.events),5,'caregiver snapshot')
        wait_for(lambda:any(r.event_id==hazard.id for r in self.acks),5,'mock receipt')
        event=next(r for r in self.events if r.event.id==hazard.id)
        ack=next(r for r in self.acks if r.event_id==hazard.id)
        assert event.event.synthetic and not event.event.acknowledged
        assert ack.synthetic and ack.outcome=='received_by_mock'
        assert not self.goals and not self.moving
        self.cases.append(dict(case='caregiver_receipt',complete=True,event_id=ack.event_id,
                               latency_s=(ack.header.stamp-event.event.event_stamp).to_sec()))
        self.event.publish(hazard)
        changed=MonitoringEvent(header=Header(stamp=rospy.Time.now()),id=hazard.id,
                               event_type='risky_action',hazard_type=hazard.hazard_type,
                               confidence=.99,severity=3,synthetic=True)
        self.event.publish(changed)
        wait_for(lambda:all(any(r['outcome']==kind and r.get('id')==hazard.id for r in self.status)
                            for kind in ('duplicate_event','conflicting_event')),4,'dedup and conflict')
        time.sleep(.4)
        assert sum(r.event_id==hazard.id for r in self.acks)==1
        assert not self.goals and not self.moving
        self.cases.append(dict(case='duplicate_conflict_and_ack_dedup',complete=True,event_id=hazard.id))

    @staticmethod
    def connected_receivers():
        state=rospy.get_master().getSystemState()[2]
        return dict(state[1]).get('/phase9a/caregiver',[])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    args=parser.parse_args()
    rospy.init_node('phase9a_trial')
    if rospy.get_param('/phase9a/mode','')!='cv' or rospy.has_param('/robot_description'):
        raise RuntimeError('Use the synthetic-only CV master')
    fixture=Fixture(args.directory)
    try:
        fixture.run()
    finally:
        (args.directory/'contract.json').write_text(json.dumps(fixture.cases,indent=2)+'\n')
    if not all(case['complete'] for case in fixture.cases):
        raise RuntimeError('One or more contracts failed')


if __name__=='__main__':
    main()
