#!/usr/bin/env python3
"""Deterministic HRI decisions. Publishes speech and caregiver events only."""
import copy
from collections import OrderedDict
import json
import math
import re
import threading
import time
import uuid

import rospy
from std_msgs.msg import Bool, Header, String, Time
from toddler_sim.msg import (CaregiverEvent, InteractionRequest, MonitoringEvent,
                             RecognizedSpeech, SpeechIntent, SpeechPlayback)


INTENTS={'hello':'hello','stop':'stop','be quiet':'quiet','sing a song':'song',
         'thank you':'thanks','repeat':'repeat'}
EVENTS={
    'greeting':('initial',1), 'hazard':('hazard',4), 'risky_action':('risky_action',4), 'system_fault':('',5),
    'pose_estimate':('',3), 'sensor_loss':('',5), 'localization_invalid':('',5), 'navigation_failure':('',3),
    'target_lost':('',3), 'target_acquired':('acquired',1), 'target_reacquired':('reacquired',1),
    'caregiver_attention':('caregiver',3),
}


class Manager:
    def __init__(self):
        self.cfg=rospy.get_param('~')
        self.lock=threading.RLock()
        self.last_audio={}
        self.last_priority={}
        self.recent=OrderedDict()
        self.request_key=OrderedDict()
        self.events=OrderedDict()
        self.quiet=False
        self.last_spoken=''
        self.state='idle'
        self.state_stamp=0.
        self.health_stamp=0.
        self.hazard=False
        self.ever_target=False
        self.had_target=False
        self.pub=rospy.Publisher('/hri/request',InteractionRequest,queue_size=16)
        self.caregiver=rospy.Publisher('/hri/caregiver',CaregiverEvent,queue_size=40)
        self.intents=rospy.Publisher('/hri/intent',SpeechIntent,queue_size=16)
        self.cancel=rospy.Publisher('/hri/cancel_conversation',Time,queue_size=4)
        self.status=rospy.Publisher('/hri/status',String,queue_size=20,latch=True)
        self.subs=[
            rospy.Subscriber('/hri/speech',RecognizedSpeech,self.speech,queue_size=10),
            rospy.Subscriber('/hri/monitoring',MonitoringEvent,self.monitor,queue_size=30),
            rospy.Subscriber('/hri/playback',SpeechPlayback,self.playback,queue_size=20),
            rospy.Subscriber('/phase7/status',String,self.following,queue_size=5),
            rospy.Subscriber('/phase6/synthetic/hazard_inhibit',Bool,self.hazard_input,queue_size=4),
        ]
        self.note('ready','')

    def note(self,outcome,ident):
        self.status.publish(String(data=json.dumps(dict(stamp=rospy.get_time(),outcome=outcome,id=ident,
            monitoring_state=self.state,quiet=self.quiet,hazard=self.hazard))))

    def fresh(self,stamp,limit,confidence,minimum):
        return (math.isfinite(confidence) and minimum<=confidence<=1.
                and stamp.to_sec()>0 and -.05<=rospy.get_time()-stamp.to_sec()<=limit)

    @staticmethod
    def remember(table,key,value,size=256):
        table[key]=value
        table.move_to_end(key)
        while len(table)>size:
            table.popitem(last=False)

    def say(self,key,priority,event_id='',cooldown=1.):
        now=time.monotonic()
        if now-self.last_audio.get(key,-math.inf)<cooldown and priority<=self.last_priority.get(key,0):
            return False
        if self.quiet and priority<=3 and key not in ('stop','quiet','caregiver'):
            return False
        self.last_audio[key]=now
        self.last_priority[key]=priority
        stamp=rospy.Time.now()
        ident=uuid.uuid4().hex
        self.remember(self.request_key,ident,key)
        self.pub.publish(InteractionRequest(header=Header(stamp=stamp),id=ident,event_id=event_id,
            response_key=key,text=self.cfg['responses'][key],priority=priority,ttl=10. if priority>=4 else 5.))
        return True

    def speech(self,msg):
        text=' '.join(re.findall(r'[a-z]+',msg.text.lower()))
        intent=INTENTS.get(text,'unknown')
        with self.lock:
            if not self.fresh(msg.header.stamp,self.cfg['speech_freshness'],msg.confidence,
                              self.cfg['vosk_confidence'] if msg.source=='vosk_file'
                              else self.cfg['speech_confidence']) or not msg.id:
                outcome='invalid_or_stale'
            elif ('speech',msg.id) in self.recent:
                outcome='duplicate'
            elif intent=='unknown':
                outcome='unknown'
            else:
                self.remember(self.recent,('speech',msg.id),True)
                outcome='handled'
                if intent in ('stop','quiet'):
                    self.quiet=True
                    self.cancel.publish(Time(data=rospy.Time.now()))
                    if not self.say(intent,3,cooldown=2.):
                        outcome='suppressed'
                elif intent=='repeat':
                    if (not self.last_spoken or time.monotonic()-self.last_audio.get('repeat',-math.inf)<
                            self.cfg['repeat_cooldown'] or not self.say(self.last_spoken,2,cooldown=.7)):
                        outcome='suppressed'
                    else:
                        self.last_audio['repeat']=time.monotonic()
                elif not self.say(intent,1 if intent=='song' else 2):
                    outcome='suppressed'
            self.intents.publish(SpeechIntent(header=msg.header,id=msg.id,intent=intent,
                                               confidence=msg.confidence,disposition=outcome))
            self.note('speech_'+outcome,msg.id)

    def handle(self,msg):
        if (msg.event_type not in EVENTS or not msg.id or not 1<=msg.severity<=3
                or not self.fresh(msg.header.stamp,self.cfg['event_freshness'],msg.confidence,
                                  self.cfg['event_confidence'])):
            self.note('event_invalid_or_stale',msg.id)
            return
        previous=self.events.get(msg.id)
        if previous and (previous.event_type!=msg.event_type or previous.hazard_type!=msg.hazard_type or previous.synthetic!=msg.synthetic
                         or previous.event_stamp>msg.header.stamp):
            self.note('event_conflict',msg.id)
            return
        if previous and msg.header.stamp==previous.event_stamp:
            self.note('event_duplicate',msg.id)
            return
        key,priority=EVENTS[msg.event_type]
        if priority==4 and msg.severity==3:
            priority=5
        rec=CaregiverEvent(header=Header(stamp=rospy.Time.now()),id=msg.id,event_stamp=msg.header.stamp,
            event_type=msg.event_type,hazard_type=msg.hazard_type,severity=msg.severity,confidence=msg.confidence,
            monitoring_state=self.state,response_key=key,playback_outcome='pending' if key else 'caregiver_only',
            system_status='hri_online',synthetic=msg.synthetic,acknowledged=False)
        self.remember(self.events,msg.id,rec)
        # Publish caregiver visibility before asking the audio process to work.
        self.caregiver.publish(rec)
        if key and not self.say(key,priority,msg.id,self.cfg['warning_cooldown'] if priority>=4 else 2.):
            rec.playback_outcome='audio_suppressed'
            rec.header.stamp=rospy.Time.now()
            self.caregiver.publish(rec)
        self.note('event_reported',msg.id)

    def monitor(self,msg):
        with self.lock:
            self.handle(msg)

    def local_event(self,event,severity):
        self.handle(MonitoringEvent(header=Header(stamp=rospy.Time.now()),id=uuid.uuid4().hex,
                          event_type=event,hazard_type='synthetic_inhibition' if event=='hazard' else '',severity=severity,confidence=1.,synthetic=True))

    def hazard_input(self,msg):
        with self.lock:
            if msg.data and not self.hazard:
                self.hazard=True
                if self.cfg.get('report_boolean_hazards', True):
                    self.local_event('hazard',3)
            else:
                self.hazard=msg.data

    def following(self,msg):
        try:
            state=json.loads(msg.data)
            stamp=float(state['stamp'])
            label=state['state']
        except (ValueError,KeyError,TypeError):
            return
        with self.lock:
            if not self.fresh(rospy.Time.from_sec(stamp) if math.isfinite(stamp) and stamp>=0 else rospy.Time(),
                              self.cfg['event_freshness'],1.,1.) or stamp<=self.state_stamp:
                return
            old=self.state
            self.state,self.state_stamp=label,stamp
            if label!=old and label in ('target_lost','navigation_failure','localization_invalid'):
                self.local_event(label,2 if label!='localization_invalid' else 3)
            target=bool(state.get('target')) and label in ('stationary_observation','following','goal_completion')
            if target and not self.had_target:
                self.local_event('target_reacquired' if self.ever_target else 'target_acquired',1)
                self.ever_target=True
                self.had_target=True
            if label=='target_lost':
                self.had_target=False
            if state.get('reason')=='scan_or_costmap_unhealthy' and stamp-self.health_stamp>=5.:
                self.health_stamp=stamp
                self.local_event('sensor_loss',3)
            if old!=label:
                self.note('following_transition','')

    def playback(self,msg):
        if msg._connection_header.get('callerid')!='/hri_tts':
            return
        with self.lock:
            if msg.outcome=='completed' and msg.id and not msg.event_id:
                # Only completed conversational speech is repeatable.
                if self.request_key.get(msg.id) in ('hello','thanks','song'):
                    self.last_spoken=self.request_key[msg.id]
            if msg.event_id in self.events:
                prior=self.events[msg.event_id]
                rec=copy.deepcopy(prior)
                rec.header.stamp=rospy.Time.now()
                rec.playback_outcome=msg.outcome
                self.caregiver.publish(rec)

if __name__=='__main__':
    rospy.init_node('hri_manager')
    Manager()
    rospy.spin()
