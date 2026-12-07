#!/usr/bin/env python3
"""Playback-aware offline file recognizer. Capture and microphone drivers stay outside."""
import json
from pathlib import Path
import queue
import time
from wave import Error as wave_error

import rospy
from std_msgs.msg import Bool, String
from toddler_sim.msg import RecognizedSpeech, SpeechFile
from hri_audio import Decoder, VoskDecoder


class Adapter:
    def __init__(self):
        self.root=Path(rospy.get_param('~audio_inbox')).resolve()
        self.jobs=queue.Queue(maxsize=2)
        self.gate=(True,0.,0)
        self.pub=rospy.Publisher('/hri/speech',RecognizedSpeech,queue_size=8)
        self.status=rospy.Publisher('/hri/asr/status',String,queue_size=12)
        self.subs=[rospy.Subscriber('/hri/audio_file',SpeechFile,self.submit,queue_size=4),
                   rospy.Subscriber('/hri/playback_active',Bool,self.playback,queue_size=1)]
        self.decoder=None
        self.backend=rospy.get_param('~backend','pocketsphinx')
        if self.backend not in ('pocketsphinx','vosk'):
            raise ValueError('Unsupported speech backend')
        self.vosk_root=rospy.get_param('~vosk_root','/tmp/jethexa-phase8-vosk')

    def playback(self,msg):
        active,until,epoch=self.gate
        if msg.data and not active:
            epoch+=1
        self.gate=(msg.data,time.monotonic()+.30 if active and not msg.data else until,epoch)

    def gated(self):
        active,until,_=self.gate
        return active or time.monotonic()<until

    def note(self,req,outcome,elapsed=0.,text='',confidence=0.):
        self.status.publish(String(data=json.dumps(dict(id=req.id,outcome=outcome,
            decode_s=elapsed,backend=self.backend,text=text,confidence=confidence,stamp=rospy.get_time()))))

    def submit(self,req):
        if self.gated():
            self.note(req,'playback_gate')
            return
        try:
            self.jobs.put_nowait((req,self.gate[2],time.monotonic()))
        except queue.Full:
            self.note(req,'queue_full')

    def process(self,req,epoch,received):
        begin=time.monotonic()
        if self.gated() or epoch!=self.gate[2]:
            self.note(req,'playback_gate')
            return
        if (not req.id or not -.05<=rospy.get_time()-req.header.stamp.to_sec()<=6.
                or begin-received>2.):
            self.note(req,'stale_request')
            return
        path=(self.root/req.filename).resolve()
        if path.parent!=self.root or path.suffix.lower()!='.wav' or not path.is_file():
            self.note(req,'invalid_file')
            return
        try:
            if self.decoder is None:
                self.decoder=VoskDecoder(self.vosk_root) if self.backend=='vosk' else Decoder()
            text,confidence=self.decoder.decode(path)
        except (OSError,ValueError,RuntimeError,wave_error) as error:
            rospy.logwarn('ASR request failed: %s',error)
            self.note(req,'engine_or_input_error',time.monotonic()-begin)
            return
        elapsed=time.monotonic()-begin
        if self.gated() or epoch!=self.gate[2]:
            self.note(req,'playback_overlap',elapsed)
            return
        self.note(req,'decoded',elapsed,text,confidence)
        self.pub.publish(RecognizedSpeech(header=req.header,id=req.id,text=text,confidence=confidence,
                                         source=self.backend+'_file',synthetic=req.synthetic))

    def run(self):
        try:
            while not rospy.is_shutdown():
                try:
                    job=self.jobs.get(timeout=.2)
                except queue.Empty:
                    continue
                self.process(*job)
        finally:
            if self.decoder:
                self.decoder.close()


if __name__=='__main__':
    rospy.init_node('hri_asr')
    Adapter().run()
