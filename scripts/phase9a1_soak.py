#!/usr/bin/env python3
"""Sustained Phase 9A virtual workload, with streaming event and rate records."""
import argparse
from collections import Counter, deque
import csv
import json
from pathlib import Path
import threading
import time

from actionlib_msgs.msg import GoalID
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
import rospy
from std_msgs.msg import Bool, String
from toddler_sim.msg import CaregiverSnapshot, MonitoringEvent, SpeechFile, SpeechPlayback, TargetObservation


class Soak:
    def __init__(self, folder):
        self.folder = folder
        self.start = time.monotonic()
        self.ros_start = rospy.get_time()
        self.lock = threading.RLock()
        self.count = Counter()
        self.status = {}
        self.latest = {}
        self.log = (folder/'events.jsonl').open('x', buffering=1)
        self.recent_commands = deque(maxlen=120)
        self.subs = []
        for topic, kind, name in (
                ('/phase9a/status', String, 'system'), ('/phase7/status', String, 'following'),
                ('/phase6/validation/status', String, 'guard'), ('/phase7/target', TargetObservation,'target'),
                ('/phase6/obstacle_scan', LaserScan,'scan'), ('/phase6/reference/validated_cmd_vel',Twist,'command'),
                ('/move_base/cancel',GoalID,'cancel'), ('/hri/asr/status',String,'asr'),
                ('/hri/playback',SpeechPlayback,'playback'), ('/phase9a/caregiver',CaregiverSnapshot,'caregiver')):
            self.subs.append(rospy.Subscriber(topic,kind,self.observe,name,queue_size=12))
        self.target = rospy.Publisher('/phase7/synthetic/target_control',String,queue_size=2)
        self.hazard = rospy.Publisher('/phase6/synthetic/hazard_inhibit',Bool,queue_size=2,latch=True)
        self.monitor = rospy.Publisher('/phase9a/perception/event',MonitoringEvent,queue_size=2)
        self.audio = rospy.Publisher('/hri/audio_file',SpeechFile,queue_size=2)
        self.last_reason = {}

    def event(self, name, **fields):
        with self.lock:
            row=dict(event=name, wall_s=time.monotonic()-self.start, ros_s=rospy.get_time()-self.ros_start, **fields)
            print(json.dumps(row),file=self.log)

    def observe(self,msg,name):
        with self.lock:
            self.count[name]+=1
            if name in ('target','scan'):
                return
            if name=='command':
                self.recent_commands.append((time.monotonic(),bool(msg.linear.x or msg.linear.y or msg.angular.z)))
                return
            if name in ('system','following','guard','asr'):
                data=json.loads(msg.data)
                self.latest[name]=data
                if name=='system':
                    self.status=data
                    signature=(data['ready'],data['isolated'],tuple(data.get('health',{}).get('missing_nodes',[])))
                elif name=='following':
                    signature=(data['state'],data['reason'],(data.get('goal') or {}).get('id'))
                elif name=='guard':
                    signature=data['reason']
                else:
                    self.event(name,id=data.get('id'),outcome=data.get('outcome'),decode_s=data.get('decode_s'))
                    return
                if self.last_reason.get(name)!=signature:
                    self.last_reason[name]=signature
                    self.event(name,value=signature)
            elif name=='caregiver':
                self.event(name,id=msg.event.id,kind=msg.event.event_type,
                           local_latency_s=(rospy.Time.now()-msg.event.event_stamp).to_sec(),
                           lifecycle=msg.lifecycle,outcome=msg.event.playback_outcome)
            elif name=='playback':
                self.event(name,id=msg.id,outcome=msg.outcome,generation_s=msg.generation_s)
            elif name=='cancel':
                self.event(name,id=msg.id)

    def control(self, **fields):
        self.target.publish(String(data=json.dumps(fields)))
        self.event('target_fixture',fields=fields)

    def cycle(self,index,stage):
        if stage==0:
            pose = self.status.get('data',{}).get('pose',{}).get('xy')
            if pose:
                self.control(x=pose[0]+1.,y=pose[1],visible=True,vx=0.,vy=0.)
        elif stage==4:
            self.control(visible=True,vx=.14)
        elif stage==6:
            self.control(vx=0.)
        elif stage==9:
            self.event('hazard_assert',cycle=index)
            begin=time.monotonic()
            self.hazard.publish(Bool(data=True))
            return begin
        elif stage==12:
            self.hazard.publish(Bool(data=False))
            self.control(visible=False,vx=0.)
        elif stage==15:
            self.control(visible=True)
        elif stage==23:
            self.event('audio_fixture',cycle=index)
            req=SpeechFile(id='soak-hello-'+str(index),filename='demo-hello.wav',synthetic=True)
            req.header.stamp=rospy.Time.now()
            self.audio.publish(req)
        elif stage==32:
            event=MonitoringEvent(id='soak-risk-'+str(index),event_type='risky_action',
                                  severity=2,confidence=.98,synthetic=True)
            event.header.stamp=rospy.Time.now()
            self.monitor.publish(event)
            self.event('risk_fixture',cycle=index)
        return None

    def run(self,duration):
        deadline=time.monotonic()+40
        while not rospy.is_shutdown() and not self.status.get('ready'):
            if time.monotonic()>deadline:
                raise RuntimeError('Phase 9A reference did not become ready')
            time.sleep(.2)
        self.start=time.monotonic()
        self.ros_start=rospy.get_time()
        self.event('soak_begin',duration_s=duration)
        last=-1
        hazard=None
        with (self.folder/'rates.csv').open('x',buffering=1) as handle:
            writer=csv.writer(handle,lineterminator='\n')
            labels=('system','following','guard','scan','target','command','cancel','asr','playback','caregiver')
            writer.writerow(('wall_s','reference_s','graph_ready','graph_isolated','timeline_entries')+labels)
            while not rospy.is_shutdown():
                elapsed=time.monotonic()-self.start
                if elapsed>=duration:
                    break
                beat=int(elapsed)
                if beat!=last:
                    last=beat
                    with self.lock:
                        writer.writerow((elapsed,rospy.get_time()-self.ros_start,self.status.get('ready'),
                                         self.status.get('isolated'),len(self.status.get('timeline',[])))+
                                        tuple(self.count[key] for key in labels))
                        if not self.status.get('isolated'):
                            raise RuntimeError('Motion isolation no longer holds')
                        if hazard is not None and time.monotonic()-hazard>=1.5:
                            late=[moving for t,moving in self.recent_commands if hazard+.65<=t<=hazard+1.5]
                            self.event('hazard_window',samples=len(late),nonzero=sum(late))
                            hazard=None
                    new=self.cycle(beat//75,beat%75)
                    hazard=hazard if new is None else new
                time.sleep(.08)
        return dict(complete=not rospy.is_shutdown(),wall_s=time.monotonic()-self.start,
                    reference_s=rospy.get_time()-self.ros_start,counts=dict(self.count))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('--seconds',type=int,default=1800)
    args=parser.parse_args()
    rospy.init_node('phase9a_trial')
    if (rospy.get_param('/phase9a/mode', '')!='virtual' or rospy.has_param('/robot_description')
            or not rospy.get_param('/phase9a/jethexa_disarmed',False)):
        raise RuntimeError('Requires the isolated virtual mode without a Gazebo robot')
    soak=Soak(args.directory)
    result=dict(complete=False)
    try:
        result=soak.run(args.seconds)
    except Exception as exc:
        result['error']=repr(exc)
        raise
    finally:
        soak.event('soak_end',result=result)
        (args.directory/'report.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':
    main()
