#!/usr/bin/env python3
"""Independent CV, sustained monitoring and fault-isolation scenarios."""
import argparse
from collections import Counter
import json
from pathlib import Path
import time

import rospy
from std_msgs.msg import Bool, Header, String
from toddler_sim.msg import CaregiverSnapshot, MonitoringEvent, PerceptionHealth, SpeechFile, TargetObservation

from hri_trial import Trial
from following_trial import Capture
from measure_motion import wait_for


def stamped(frame=''):
    return Header(stamp=rospy.Time.now(), frame_id=frame)


class Integration:
    def __init__(self, directory):
        self.out = directory
        self.audio = Trial(directory)
        self.states, self.perception, self.delivery = [], [], []
        self.subs = [
            rospy.Subscriber('/phase9a/status', String, lambda m: self.states.append(json.loads(m.data))),
            rospy.Subscriber('/phase9a/perception/status', String,
                             lambda m: self.perception.append(json.loads(m.data))),
            rospy.Subscriber('/phase9a/caregiver', CaregiverSnapshot, self.delivery.append),
        ]
        self.event = rospy.Publisher('/phase9a/perception/event', MonitoringEvent, queue_size=10)
        self.milestones = []

    def mark(self, name):
        self.milestones.append(dict(case=name, ros_s=rospy.get_time(), wall_s=time.monotonic()))

    def ready(self):
        wait_for(lambda: self.states and self.states[-1]['ready'], 28, 'integrated readiness')
        assert self.states[-1]['isolated']
        self.audio.graph(True)

    def seen(self, name):
        return any(r['outcome'] == name for r in self.perception)

    def publish(self, ident, kind, age=0., severity=2):
        self.mark(ident)
        self.event.publish(MonitoringEvent(header=Header(stamp=rospy.Time.now()-rospy.Duration(age)),
            id=ident, event_type=kind, severity=severity, hazard_type='synthetic_fixture',
            confidence=.98, synthetic=True))

    def cv(self):
        self.ready()
        cap = Capture(self.out, 'realistic')
        health = rospy.Publisher('/phase9a/perception/health', PerceptionHealth, queue_size=2)
        target = rospy.Publisher('/phase9a/perception/target', TargetObservation, queue_size=2)
        clear = rospy.Publisher('/phase9a/synthetic/clear_hazard', Bool, queue_size=2)
        wait_for(lambda: all(p.get_num_connections() for p in (health, target, clear, self.event)),
                 5, 'CV input connections')

        def send(metric, seconds, age=0., confidence=.98, health_flag=True):
            until = time.monotonic() + seconds
            while time.monotonic() < until:
                health.publish(PerceptionHealth(header=stamped(), source='synthetic_fixture',
                                                synthetic=True, healthy=health_flag))
                header = stamped('sim_camera')
                header.stamp -= rospy.Duration(age)
                obs = TargetObservation(header=header, target_id='synthetic-child', visible=True,
                     synthetic=True, confidence=confidence, has_image_roi=True,
                     has_metric_position=metric, position_sigma_m=.03)
                obs.image_roi.width, obs.image_roi.height = 96, 155
                obs.metric_position.header = Header(stamp=header.stamp, frame_id='map')
                obs.metric_position.point.x = 1.0
                target.publish(obs)
                time.sleep(.08)

        try:
            cap.current = 'image-only'
            send(False, .6)
            assert self.seen('image_only')
            assert not cap.observations
            cap.current = 'synthetic-metric'
            send(True, 1.1)
            wait_for(lambda: any(s['reason']=='monitoring_only' for s in cap.states), 3, 'stationary observation')
            cap.current = 'publisher-silence'
            time.sleep(.85)
            assert any(s['state'] == 'target_lost' for s in cap.states if s['case']=='publisher-silence')
            cap.current = 'unhealthy'
            send(True, .4, health_flag=False)
            cap.current = 'stale'
            send(True, .4, age=1.0)
            cap.current = 'weak'
            send(True, .4, confidence=.30)
            assert self.seen('invalid_target')
            cap.current = 'reacquire'
            send(True, 1.1)
            for state in ('pose_estimate', 'risky_action', 'hazard'):
                self.publish(state, state, severity=3 if state == 'hazard' else 2)
                wait_for(lambda: any(m.event.id == state for m in self.delivery), 5, 'caregiver '+state)
                if state == 'risky_action':
                    self.audio.await_play('started', event=state, seconds=8)
            self.publish('hazard', 'hazard', severity=3)
            self.publish('hazard', 'risky_action')
            self.publish('stale-event', 'hazard', age=8.)
            wait_for(lambda: all(self.seen(o) for o in ('duplicate_event','conflicting_event','invalid_event')),
                     5, 'event validation')
            wait_for(lambda: any(s['state']=='hazard_inhibition' for s in cap.states), 4, 'hazard')
            self.audio.await_play('started', event='hazard', seconds=12)
            clear.publish(Bool(data=True))
            self.mark('clear')
            assert not any(row['goal_id'] for row in cap.states)
            assert not any(row['x'] or row['y'] or row['yaw'] for row in cap.commands)
        finally:
            return_data = cap.save()
        return return_data

    def sustained(self, seconds):
        self.ready()
        cap = Capture(self.out,'realistic')
        try:
            wait_for(lambda: cap.control.get_num_connections() and cap.states and cap.poses,
                     8, 'sustained fixture connections')
            cap.set('stationary_sustained', .8, x=1.,y=0.,visible=True)
            begin = time.monotonic()
            while time.monotonic()-begin < seconds:
                self.publish('sustain-{}'.format(len(self.milestones)), 'pose_estimate')
                time.sleep(4.)
            assert any(s['reason']=='monitoring_only' for s in cap.states)
            assert all(not s['goal_id'] for s in cap.states)
            assert not any(r['x'] or r['y'] or r['yaw'] for r in cap.commands)
            assert self.states[-1]['ready']
            assert len(self.delivery) >= min(seconds//4, 3)
        finally:
            result = cap.save()
        return result

    def virtual_goal(self):
        self.ready()
        cap = Capture(self.out, 'realistic')
        try:
            wait_for(lambda: cap.control.get_num_connections() and cap.states and cap.poses,
                     8, 'synthetic target fixture connections')
            cap.set('anchor',1.1,x=1.,y=0.,visible=True)
            cap.set('approach',1.75,vx=.14)
            cap.set('settle',.25,vx=0.)
            cap.active(6.)
            def succeeded():
                issued = {e['id'] for e in cap.events if e['event']=='goal'}
                return next((e['id'] for e in cap.events if e['event']=='result'
                             and e.get('id') in issued and e.get('code')==3), None)
            wait_for(succeeded, 27, 'successful isolated goal')
            goal = succeeded()
            time.sleep(.5)
            assert any(r['x'] or r['y'] or r['yaw'] for r in cap.commands)
        finally:
            result = cap.save()
        result['goal_id'] = goal
        return result

    def failure(self, case):
        self.ready()
        cap = Capture(self.out, 'realistic')
        try:
            wait_for(lambda: cap.control.get_num_connections() and cap.states and cap.poses,
                     8, 'synthetic target fixture connections')
            cap.set('anchor',.8,x=1.,y=0.,visible=True)
            cap.set('approach',2.1,vx=.14)
            cap.set('settle',.3,vx=0.)
            cap.active(8.)
            if case == 'asr':
                time.sleep(.55)
                self.audio.audio.publish(SpeechFile(header=stamped(), id='asr-fault',
                                                     filename='demo-hello.wav', synthetic=True))
                wait_for(lambda:any(m.get('id')=='asr-fault' and m.get('outcome')=='engine_or_input_error'
                                    for m in self.audio.asr), 8, 'ASR engine failure')
            elif case == 'consumer':
                import rosnode
                succeeded, _ = rosnode.kill_nodes(['/hri_recorder'])
                assert '/hri_recorder' in succeeded
            elif case == 'navigation':
                import rosnode
                succeeded, _ = rosnode.kill_nodes(['/move_base'])
                assert '/move_base' in succeeded
                # move_base is a required process. This fixture verifies whole-stack
                # termination rather than expecting to publish on a terminated master.
                def stopped():
                    try:
                        return '/navigation_reference' not in rosnode.get_node_names()
                    except (OSError, rosnode.ROSNodeIOException):
                        return True
                wait_for(stopped, 8, 'required navigation process shutdown')
                result = cap.save()
                result['required_stack_shutdown'] = True
                return result
            cap.intervention('hazard',lambda:cap.hazard.publish(Bool(data=True)),1.0)
            wait_for(lambda:any(m.event.event_type=='hazard' for m in self.delivery),
                     6, 'caregiver hazard')
            if case in ('engine_failed','playback_failed'):
                self.audio.await_play(case, seconds=8)
            marker = [r['stamp'] for r in cap.events if r['case']=='hazard' and r['event']=='intervention'][-1]
            samples = [r for r in cap.commands if r['stamp'] >= marker+.65]
            assert samples and not any(r['x'] or r['y'] or r['yaw'] for r in samples)
            assert any(r['state']=='hazard_inhibition' for r in cap.states)
        finally:
            result = cap.save()
        return result

    def save(self):
        self.audio.save()
        (self.out/'perception.json').write_text(json.dumps(self.perception, indent=2))
        (self.out/'system-states.json').write_text(json.dumps(self.states, indent=2))
        (self.out/'milestones.json').write_text(json.dumps(self.milestones, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('case',choices=('cv','sustained','goal','engine_failed','playback_failed','asr','consumer','navigation'))
    parser.add_argument('--seconds',type=int,default=60)
    args = parser.parse_args()
    rospy.init_node('phase9a_trial')
    if not rospy.get_param('/phase9a/jethexa_disarmed', False):
        raise RuntimeError('Use the isolated Phase 9A launch')
    trial = Integration(args.directory)
    result = dict(case=args.case, complete=False)
    try:
        if args.case == 'cv':
            values = trial.cv()
        elif args.case == 'sustained':
            values = trial.sustained(args.seconds)
        elif args.case == 'goal':
            values = trial.virtual_goal()
        else:
            values = trial.failure(args.case)
        result.update(values, complete=True)
    except Exception as exc:
        result['error'] = repr(exc)
        raise
    finally:
        trial.save()
        (args.directory/'report.json').write_text(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
