#!/usr/bin/env python3
"""ROS trials for priority, speech and isolation on fresh local masters."""
import argparse
import csv
import json
import os
from pathlib import Path
import time
import xmlrpc.client

import rospy
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import SetBool
from toddler_sim.msg import (CaregiverEvent, MonitoringEvent, RecognizedSpeech,
                             SpeechFile, SpeechIntent, SpeechPlayback)

from following_trial import Capture
from mapping_trial import node_cpu
from measure_motion import wait_for


class Trial:
    def __init__(self,out):
        self.out=out
        self.events=[]
        self.playbacks=[]
        self.caregiver=[]
        self.asr=[]
        self.intents=[]
        self.status=[]
        self.speech=rospy.Publisher('/hri/speech',RecognizedSpeech,queue_size=8)
        self.monitor=rospy.Publisher('/hri/monitoring',MonitoringEvent,queue_size=8)
        self.audio=rospy.Publisher('/hri/audio_file',SpeechFile,queue_size=2)
        self.sub=[rospy.Subscriber('/hri/playback',SpeechPlayback,self.playbacks.append),
                  rospy.Subscriber('/hri/caregiver',CaregiverEvent,self.caregiver.append),
                  rospy.Subscriber('/hri/status',String,lambda m:self.status.append(json.loads(m.data))),
                  rospy.Subscriber('/hri/intent',SpeechIntent,self.intents.append),
                  rospy.Subscriber('/hri/asr/status',String,lambda m:self.asr.append(json.loads(m.data)))]

    def event(self,name,ident=''):
        self.events.append(dict(name=name,id=ident,stamp=rospy.get_time(),wall=time.monotonic()))

    def word(self,ident,text,confidence=.98,age=0.):
        self.event('speech_fixture',ident)
        self.speech.publish(RecognizedSpeech(header=Header(stamp=rospy.Time.now()-rospy.Duration(age)),
            id=ident,text=text,confidence=confidence,source='synthetic_text_fixture',synthetic=True))

    def report(self,ident,kind='hazard',severity=3,age=0.,confidence=.98):
        self.event('monitor_fixture',ident)
        self.monitor.publish(MonitoringEvent(header=Header(stamp=rospy.Time.now()-rospy.Duration(age)),
            id=ident,event_type=kind,hazard_type='synthetic_floor_obstacle' if kind=='hazard' else '',
            severity=severity,confidence=confidence,synthetic=True))

    def keys(self,outcome):
        return [r for r in self.playbacks if r.outcome==outcome]

    def await_play(self,outcome,after=0,event=None,seconds=12):
        def ready():
            return next((r for r in self.playbacks[after:] if r.outcome==outcome
                         and (event is None or r.event_id==event)),None)
        wait_for(ready,seconds,'playback '+outcome)
        return ready()

    def graph(self,enabled):
        pubs,subs,services=rospy.get_master().getSystemState()[2]
        (self.out/'ros-graph.json').write_text(json.dumps(dict(publishers=pubs,subscribers=subs,services=services),indent=2)+'\n')
        owned={topic for topic,nodes in pubs if any(n in ('/hri_manager','/hri_tts','/hri_asr') for n in nodes)}
        if any(not topic.startswith('/hri/') and topic!='/rosout' for topic in owned):
            raise RuntimeError('Unexpected HRI topic')
        if enabled and not owned:
            raise RuntimeError('HRI is unavailable')

    def ready(self):
        wait_for(lambda:self.status and self.speech.get_num_connections()
                 and self.monitor.get_num_connections() and self.audio.get_num_connections(),25,'HRI graph')

    def decision(self):
        self.ready()
        self.graph(True)
        self.report('greeting','greeting',1)
        self.await_play('completed',event='greeting')
        n=len(self.playbacks)
        self.word('sing','sing a song')
        song=self.await_play('started',after=n)
        self.event('file_while_playing','gated-file')
        self.audio.publish(SpeechFile(header=Header(stamp=rospy.Time.now()),id='gated-file',
                                      filename='demo-hello.wav',synthetic=True))
        self.report('critical')
        self.report('caregiver','caregiver_attention',2)
        ended=self.await_play('interrupted',after=n)
        if ended.id!=song.id:
            raise RuntimeError('Wrong playback interrupted')
        self.await_play('started',event='critical')
        self.report('critical-refresh')
        self.report('stale','hazard',3,age=5.)
        self.report('low-monitor-confidence','risky_action',2,confidence=.2)
        self.await_play('completed',event='critical')
        self.await_play('completed',event='caregiver')
        time.sleep(.4)
        # Actual audio passes through the ROS file adapter.
        self.event('file_request','ros-audio-hello')
        self.audio.publish(SpeechFile(header=Header(stamp=rospy.Time.now()),id='ros-audio-hello',
                                      filename='demo-hello.wav',synthetic=True))
        wait_for(lambda:any(r.id=='ros-audio-hello' for r in self.intents),12,'file intent')
        intro=next(r for r in self.intents if r.id=='ros-audio-hello')
        if intro.disposition=='handled':
            self.await_play('completed',after=n,event='')
        time.sleep(1.1)
        n=len(self.playbacks)
        self.word('repeat-command','repeat')
        if intro.disposition=='handled':
            self.await_play('completed',after=n)
        self.word('unknown','go to the door')
        self.word('low-confidence','hello',confidence=.01)
        self.word('stale-command','hello',age=12.)
        n=len(self.playbacks)
        self.word('sing-again','sing a song')
        self.await_play('started',after=n)
        self.word('stop','stop')
        self.await_play('cancelled',after=n)
        self.await_play('completed',after=n)
        self.word('quiet','be quiet')
        self.word('quiet-hello','hello')
        time.sleep(2.6)

    def unavailable(self,outcome):
        self.ready()
        self.graph(True)
        self.report('fault-hazard')
        self.await_play(outcome,event='fault-hazard',seconds=10)
        wait_for(lambda:any(r.id=='fault-hazard' and r.playback_outcome==outcome for r in self.caregiver),
                 4,'caregiver failure update')
        self.report('technical','sensor_loss')
        wait_for(lambda:any(r.id=='technical' for r in self.caregiver),4,'caregiver works after audio failure')

    def integration(self,enabled,visual):
        cap=Capture(self.out,'realistic')
        if enabled:
            self.ready()
            if rospy.get_param('/hri_asr/backend','pocketsphinx')=='vosk':
                self.event('warm_decoder','integration-warm-hello')
                self.audio.publish(SpeechFile(header=Header(stamp=rospy.Time.now()),id='integration-warm-hello',
                                              filename='demo-hello.wav',synthetic=True))
                wait_for(lambda:any(r.id=='integration-warm-hello' and r.disposition=='handled'
                                    for r in self.intents),12,'warm Vosk hello')
                self.await_play('completed')
        wait_for(lambda:cap.states and cap.poses and cap.control.get_num_connections(),35,'following reference')
        self.graph(enabled)
        if rospy.has_param('/robot_description'):
            raise RuntimeError('Reference test has a robot model')
        nodes=['/following','/navigation_guard','/move_base','/navigation_reference']
        if enabled:
            nodes+=['/hri_manager','/hri_tts','/hri_asr','/hri_recorder']
        start={node:node_cpu(node) for node in nodes}
        begin=time.monotonic()
        wall_ros=rospy.get_time()
        x,y=cap.poses[-1]['x'],cap.poses[-1]['y']
        try:
            cap.set('observe',2.8,x=x+1.,y=y,visible=True)
            cap.set('approach_goal',2.,vx=.14)
            cap.set('target_steady',.6,vx=0.)
            cap.active(7.)
            if visual:
                cap.screenshot()
            if enabled:
                after=len(self.playbacks)
                self.word('integration-song','sing a song')
                self.await_play('started',after=after,seconds=8)
            else:
                time.sleep(.2)
            cap.intervention('hazard',lambda:cap.hazard.publish(Bool(True)),1.)
            cap.hazard.publish(Bool(False))
            cap.set('restore',2.1)
            cap.set('lost',1.0,visible=False)
            cap.set('reacquire',2.1,visible=True)
            cap.intervention('localization',lambda:rospy.set_param('/phase6/reference/uncertain',True),1.1)
            rospy.set_param('/phase6/reference/uncertain',False)
            cap.set('localization-restored',1.4)
            cap.intervention('sensor-loss',lambda:rospy.ServiceProxy('/phase6/enable_scan',SetBool)(False),1.1)
            rospy.ServiceProxy('/phase6/enable_scan',SetBool)(True)
            cap.set('sensor-restored',2.)
        finally:
            cap.hazard.publish(Bool(True))
            time.sleep(.15)
            result=cap.save()
        elapsed=time.monotonic()-begin
        rss={}
        for node in nodes:
            _,_,uri=rospy.get_master().lookupNode(node)
            _,_,pid=xmlrpc.client.ServerProxy(uri).getPid(rospy.get_name())
            stat=Path('/proc/{}/status'.format(pid)).read_text()
            rss[node]=int(next(s for s in stat.splitlines() if s.startswith('VmRSS:')).split()[1])
        result.update(wall_s=elapsed,ros_elapsed_s=rospy.get_time()-wall_ros,
                   cpu_pct={node:100*(node_cpu(node)-start[node])/elapsed for node in nodes},rss_kib=rss)
        return result

    def save(self):
        with (self.out/'trial-events.csv').open('w') as f:
            writer=csv.DictWriter(f,fieldnames=['name','id','stamp','wall'])
            writer.writeheader()
            writer.writerows(self.events)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('mode',choices=('decision','engine_failed','playback_failed','integrated','baseline'))
    parser.add_argument('--visual',action='store_true')
    args=parser.parse_args()
    port=os.environ.get('TODDLER_SIM_ROS_PORT')
    if not port or port=='11311' or os.environ.get('ROS_MASTER_URI')!='http://127.0.0.1:'+port:
        parser.error('Use a fresh loopback master')
    rospy.init_node('hri_trial')
    trial=Trial(args.output)
    outcome=dict(complete=False,mode=args.mode)
    try:
        if args.mode=='decision':
            trial.decision()
        elif args.mode in ('engine_failed','playback_failed'):
            trial.unavailable(args.mode)
        else:
            outcome.update(trial.integration(args.mode=='integrated',args.visual))
        outcome['complete']=True
    except Exception as ex:
        outcome['error']=repr(ex)
    finally:
        trial.save()
        (args.output/'report.json').write_text(json.dumps(outcome,indent=2,sort_keys=True)+'\n')
    if not outcome['complete']:
        raise SystemExit(outcome['error'])


if __name__=='__main__':
    main()
