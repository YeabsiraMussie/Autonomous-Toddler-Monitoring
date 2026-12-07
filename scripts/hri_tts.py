#!/usr/bin/env python3
"""Bounded, preemptible synthesis and optional ALSA output."""
import math
from pathlib import Path
import subprocess
import threading
import time
import uuid

import rospy
from std_msgs.msg import Bool, Header, Time
from toddler_sim.msg import InteractionRequest, SpeechPlayback

from hri_audio import synthesize


class Player:
    def __init__(self):
        self.mode=rospy.get_param('~playback_mode','clocked_file')
        if self.mode not in ('clocked_file','alsa'):
            raise ValueError('Unknown playback mode')
        self.output=Path(rospy.get_param('~output'))
        self.output.mkdir(parents=True,exist_ok=True)
        self.device=rospy.get_param('~alsa_device','default')
        self.rate=int(rospy.get_param('~rate',155))
        self.volume=int(rospy.get_param('~volume',80))
        self.lock=threading.Lock()
        self.queue=[]
        self.current=None
        self.cutoff=0.
        self.recent={}
        self.pub=rospy.Publisher('/hri/playback',SpeechPlayback,queue_size=20)
        self.busy=rospy.Publisher('/hri/playback_active',Bool,queue_size=1,latch=True)
        self.subs=[rospy.Subscriber('/hri/request',InteractionRequest,self.submit,queue_size=20),
                   rospy.Subscriber('/hri/cancel_conversation',Time,self.cancel,queue_size=4)]
        self.busy.publish(Bool(False))

    def note(self,req,outcome,path='',generation=0.,duration=0.):
        self.pub.publish(SpeechPlayback(header=Header(stamp=rospy.Time.now()), id=req.id,
            event_id=req.event_id,outcome=outcome,mode=self.mode,wav_path=str(path),
            generation_s=generation,duration_s=duration))

    def submit(self,req):
        if req._connection_header.get('callerid')!='/hri_manager':
            return
        now=time.monotonic()
        age=rospy.get_time()-req.header.stamp.to_sec()
        if (not math.isfinite(req.ttl) or not -.05<=age<req.ttl<=15.
                or not 1<=req.priority<=5 or not req.text or len(req.text)>300):
            self.note(req,'expired_or_invalid')
            return
        with self.lock:
            if self.cancelled(req):
                self.note(req,'cancelled')
                return
            self.recent={k:v for k,v in self.recent.items() if now-v<1.0}
            if (any(k==req.response_key and rank>=req.priority for k,rank in self.recent)
                    or any(v[2].response_key==req.response_key and v[2].priority>=req.priority for v in self.queue)
                    or self.current and self.current.response_key==req.response_key
                    and self.current.priority>=req.priority):
                self.note(req,'duplicate')
                return
            if len(self.queue)==8:
                victim=max(self.queue,key=lambda v:(-v[2].priority,v[0]))
                if victim[2].priority>=req.priority:
                    self.note(req,'queue_full')
                    return
                self.queue.remove(victim)
                self.note(victim[2],'queue_evicted')
            self.queue.append((now,now+req.ttl-max(0.,age),req))
            self.recent[(req.response_key,req.priority)]=now
            self.note(req,'queued')

    def cancel(self,msg):
        if msg._connection_header.get('callerid')=='/hri_manager':
            with self.lock:
                self.cutoff=max(self.cutoff,msg.data.to_sec())

    def cancelled(self,req):
        return req.priority<=3 and req.header.stamp.to_sec()<=self.cutoff

    def reason(self,req,deadline=None):
        with self.lock:
            if self.cancelled(req):
                return 'cancelled'
            now=time.monotonic()
            if deadline is not None and (now>=deadline or
                    not -.05<=rospy.get_time()-req.header.stamp.to_sec()<req.ttl):
                return 'expired'
            if any(entry[1]>now and entry[2].priority>req.priority and
                   not self.cancelled(entry[2]) for entry in self.queue):
                return 'interrupted'
            return None

    def play(self,req,deadline):
        skip=self.reason(req,deadline)
        if skip:
            self.note(req,skip)
            return
        path=self.output/(uuid.uuid4().hex+'.wav')
        begin=time.monotonic()
        try:
            duration=synthesize(req.text,path,self.rate,self.volume)
        except (OSError,ValueError,subprocess.SubprocessError):
            self.note(req,'engine_failed',generation=time.monotonic()-begin)
            return
        generation=time.monotonic()-begin
        skip=self.reason(req,deadline)
        if skip:
            self.note(req,skip,path,generation,duration)
            return
        playback=None
        self.busy.publish(Bool(True))
        try:
            if self.mode=='alsa':
                playback=subprocess.Popen(['aplay','-q','-D',self.device,str(path)],stderr=subprocess.DEVNULL)
            self.note(req,'started',path,generation,duration)
            end=time.monotonic()+duration
            outcome='shutdown'
            while not rospy.is_shutdown():
                outcome=self.reason(req)
                if outcome:
                    break
                if playback:
                    code=playback.poll()
                    if code is not None:
                        outcome='completed' if code==0 else 'playback_failed'
                        break
                    if time.monotonic()>end+2.:
                        outcome='playback_timeout'
                        break
                elif time.monotonic()>=end:
                    outcome='completed'
                    break
                time.sleep(.015)
            self.note(req,outcome or 'shutdown',path,generation,duration)
        except OSError:
            self.note(req,'playback_failed',path,generation,duration)
        finally:
            if playback and playback.poll() is None:
                playback.terminate()
                try:
                    playback.wait(timeout=.5)
                except subprocess.TimeoutExpired:
                    playback.kill()
                    playback.wait()
            self.busy.publish(Bool(False))

    def run(self):
        while not rospy.is_shutdown():
            with self.lock:
                now=time.monotonic()
                remaining=[]
                for entry in self.queue:
                    outcome='cancelled' if self.cancelled(entry[2]) else 'expired' if entry[1]<=now else None
                    if outcome:
                        self.note(entry[2],outcome)
                    else:
                        remaining.append(entry)
                self.queue=remaining
                entry=min(self.queue,key=lambda v:(-v[2].priority,v[0])) if self.queue else None
                if entry:
                    self.queue.remove(entry)
                    self.current=entry[2]
            if entry:
                self.play(entry[2],entry[1])
                with self.lock:
                    self.current=None
            else:
                time.sleep(.015)


if __name__=='__main__':
    rospy.init_node('hri_tts')
    Player().run()
