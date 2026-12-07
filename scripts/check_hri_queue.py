#!/usr/bin/env python3
"""Exercise the real queue methods with a deterministic fixture clock."""
import threading
import unittest
from unittest.mock import patch

import rospy
from std_msgs.msg import Header
from toddler_sim.msg import InteractionRequest
from hri_tts import Player


def request(key,priority=1,ttl=5.,stamp=10.):
    msg=InteractionRequest(header=Header(stamp=rospy.Time.from_sec(stamp)),
        id=key,response_key=key,text='Fixture text',priority=priority,ttl=ttl)
    msg._connection_header={'callerid':'/hri_manager'}
    return msg


class Queue(unittest.TestCase):
    def setUp(self):
        p=Player.__new__(Player)
        self.p=p
        p.lock=threading.Lock()
        p.queue=[]
        p.current=None
        p.recent={}
        p.cutoff=0.
        self.out=[]
        p.note=lambda msg,outcome:self.out.append((msg.id,outcome))
        self.clock=patch('hri_tts.rospy.get_time',return_value=10.)
        self.clock.start()
        self.addCleanup(self.clock.stop)

    def test_bounded_queue_and_priority_eviction(self):
        for i in range(8):
            self.p.submit(request(str(i)))
        self.p.submit(request('extra'))
        self.assertIn(('extra','queue_full'),self.out)
        self.p.submit(request('priority',5))
        self.assertEqual(len(self.p.queue),8)
        self.assertIn(('priority','queued'),self.out)
        self.assertTrue(any(v=='queue_evicted' for _,v in self.out))

    def test_duplicate_and_escalation(self):
        self.p.current=request('hazard',4)
        self.p.submit(request('hazard',4))
        self.p.submit(request('hazard',5))
        self.assertIn(('hazard','duplicate'),self.out)
        self.assertIn(('hazard','queued'),self.out)
        self.assertEqual(self.p.reason(self.p.current),'interrupted')

    def test_expiry_and_scoped_cancellation(self):
        self.p.submit(request('expired',ttl=1.,stamp=8.))
        self.assertIn(('expired','expired_or_invalid'),self.out)
        self.p.cutoff=10.
        self.p.submit(request('old_conversation'))
        self.p.submit(request('critical',5))
        self.assertIn(('old_conversation','cancelled'),self.out)
        self.assertIn(('critical','queued'),self.out)
        self.assertEqual(self.p.reason(request('expire_in_queue',5),deadline=0.),'expired')


if __name__=='__main__':
    unittest.main(verbosity=2)
