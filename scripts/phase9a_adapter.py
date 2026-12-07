#!/usr/bin/env python3
"""Validate perception inputs for the Phase 9A simulation interfaces."""
from collections import OrderedDict
import json
import math
import threading
import time

import rospy
from std_msgs.msg import Bool, String
from toddler_sim.msg import MonitoringEvent, PerceptionHealth, TargetObservation


def fresh(stamp, limit):
    return stamp.to_sec() > 0 and -.05 <= (rospy.Time.now() - stamp).to_sec() <= limit


class Adapter:
    def __init__(self):
        self.cv = rospy.get_param('/phase9a/mode') == 'cv'
        self.status = rospy.Publisher('/phase9a/perception/status', String, queue_size=8, latch=True)
        self.events = rospy.Publisher('/hri/monitoring', MonitoringEvent, queue_size=8)
        self.history = OrderedDict()
        self.lock = threading.RLock()
        self.health = None
        self.last_stamp = rospy.Time()
        self.clock = rospy.Time.now()
        self.hazard = False
        self.subs = [
            rospy.Subscriber('/phase9a/perception/health', PerceptionHealth, self.health_update, queue_size=2),
            rospy.Subscriber('/phase9a/perception/target', TargetObservation, self.target, queue_size=2),
            rospy.Subscriber('/phase9a/perception/event', MonitoringEvent, self.event, queue_size=8),
        ]
        if self.cv:
            self.targets = rospy.Publisher('/phase7/target', TargetObservation, queue_size=2)
            self.lost = rospy.Publisher('/phase7/target_lost', String, queue_size=2)
            self.inhibit = rospy.Publisher('/phase6/synthetic/hazard_inhibit', Bool, queue_size=2, latch=True)
            self.subs.append(rospy.Subscriber('/phase9a/synthetic/clear_hazard', Bool, self.clear, queue_size=1))
        self.note('started')

    def note(self, outcome, **details):
        self.status.publish(String(data=json.dumps(dict(outcome=outcome, stamp=rospy.get_time(),
                                                        hazard=self.hazard, **details))))

    def health_update(self, msg):
        with self.lock:
            self.reset_epoch()
            if (not msg.source or not fresh(msg.header.stamp, .75)
                    or self.health and msg.header.stamp <= self.health[0].header.stamp):
                self.note('invalid_health')
                return
            self.health = (msg, time.monotonic())
            self.note('healthy' if msg.healthy else 'unhealthy', source=msg.source, synthetic=msg.synthetic)

    def health_ok(self):
        return bool(self.health and self.health[0].healthy and self.health[0].synthetic
                    and time.monotonic() - self.health[1] <= .75
                    and fresh(self.health[0].header.stamp, .75))

    def reset_epoch(self):
        now = rospy.Time.now()
        if now < self.clock:
            self.last_stamp = rospy.Time()
            self.health = None
            self.history.clear()
        self.clock = now

    def target(self, msg):
        with self.lock:
            self.reset_epoch()
            if not self.cv:
                self.note('interface_observation_only', target_id=msg.target_id)
                return
            valid = (msg.target_id == 'synthetic-child' and msg.synthetic and bool(msg.header.frame_id)
                     and fresh(msg.header.stamp, .45) and msg.header.stamp > self.last_stamp
                     and math.isfinite(msg.confidence) and .75 <= msg.confidence <= 1.
                     and self.health_ok())
            if not valid or not msg.visible:
                self.lost.publish(String(data='synthetic-child'))
                self.note('invalid_target' if not valid else 'target_not_visible')
                return
            self.last_stamp = msg.header.stamp
            if not msg.has_metric_position:
                self.lost.publish(String(data='synthetic-child'))
                roi = msg.image_roi
                self.note('image_only' if msg.has_image_roi and roi.width and roi.height else 'invalid_image_roi',
                          target_id=msg.target_id)
                return
            p = msg.metric_position.point
            if (msg.metric_position.header.frame_id != 'map'
                    or msg.metric_position.header.stamp != msg.header.stamp
                    or not all(math.isfinite(v) for v in (p.x, p.y, p.z, msg.position_sigma_m))
                    or max(abs(p.x), abs(p.y)) > 10 or abs(p.z) > .25
                    or not 0 <= msg.position_sigma_m <= .12):
                self.lost.publish(String(data='synthetic-child'))
                self.note('invalid_metric')
                return
            self.targets.publish(msg)
            self.note('synthetic_metric_forwarded', target_id=msg.target_id)

    def clear(self, msg):
        with self.lock:
            if msg.data:
                self.hazard = False
                self.inhibit.publish(Bool(data=False))
                self.note('synthetic_hazard_cleared')

    def event(self, msg):
        with self.lock:
            self.reset_epoch()
            if (not msg.synthetic or not msg.id or len(msg.id) > 128
                    or msg.event_type not in ('hazard', 'risky_action', 'pose_estimate', 'caregiver_attention', 'greeting')
                    or not fresh(msg.header.stamp, 2.) or not 1 <= msg.severity <= 3
                    or not math.isfinite(msg.confidence) or not .75 <= msg.confidence <= 1.
                    or len(msg.hazard_type) > 128):
                self.note('invalid_event', id=msg.id[:128])
                return
            signature = (msg.event_type, msg.hazard_type, msg.severity)
            previous = self.history.get(msg.id)
            if previous is not None:
                self.note('duplicate_event' if previous == signature else 'conflicting_event', id=msg.id)
                return
            self.history[msg.id] = signature
            if len(self.history) > 256:
                self.history.popitem(last=False)
            if self.cv and msg.event_type == 'hazard':
                self.hazard = True
                self.inhibit.publish(Bool(data=True))
            self.events.publish(msg)
            self.note('synthetic_event_forwarded', id=msg.id, event_type=msg.event_type)


if __name__ == '__main__':
    rospy.init_node('phase9a_adapter')
    adapter = Adapter()
    rospy.spin()
