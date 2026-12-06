from pathlib import Path
import sys
root=Path('/home/hiwonder/jethexa_vm/phase-2r')
out=Path(__file__).resolve().parent
s=(root/'scripts/motion_supervisor.py').read_text()
def replace(a,b):
    global s
    assert s.count(a)==1, a
    s=s.replace(a,b)
replace('import json','import json\nimport os\nimport sys\nsys.path.insert(0, "/home/hiwonder/jethexa_vm/phase-2r/scripts")\nfrom collections import Counter\nfrom rosgraph_msgs.msg import Clock')
replace('        self.lock = threading.RLock()', '''        self.diag = DIAG
        self.lock = threading.RLock()''')
replace('        threading.Thread(target=self.poll_controllers, daemon=True).start()', '''        self.diag.node = self
        self.diag.clock_sub = rospy.Subscriber('/clock', Clock, self.diag.clock, queue_size=1)
        rospy.on_shutdown(self.diag.report)
        threading.Thread(target=self.poll_controllers, daemon=True).start()''')
replace('    def feedback(self, message):\n', '''    def feedback(self, message):
        self.diag.stream('joint_raw')
        if message._connection_header.get('callerid') != '/gazebo':
            self.diag.counts['joint_wrong_publisher'] += 1
        if set(message.name) != LEG_NAMES:
            self.diag.counts['joint_wrong_names'] += 1
        if not len(message.position) == len(message.velocity) == len(LEG_NAMES):
            self.diag.counts['joint_wrong_length'] += 1
        if not all(map(math.isfinite, list(message.position) + list(message.velocity))):
            self.diag.counts['joint_nonfinite'] += 1
''')
replace('            if 0 <= sim - message.header.stamp.to_sec() <= self.feedback_timeout:', '''            age = sim - message.header.stamp.to_sec()
            self.diag.maximum('joint_stamp_age', age)
            self.diag.maximum('joint_stamp_future', -age)
            if age < 0:
                self.diag.counts['joint_future_rejected'] += 1
            if age > self.feedback_timeout:
                self.diag.counts['joint_stale_rejected'] += 1
            if 0 <= sim - message.header.stamp.to_sec() <= self.feedback_timeout:
                self.diag.stream('joint_accepted')
                self.diag.maximum('joint_speed', max(map(abs, message.velocity)))
                self.diag.maximum('joint_target_error', max(abs(angle - self.targets[name])
                                    for name, angle in zip(message.name, message.position)))
''')
replace('    def body_feedback(self, message):\n', '''    def body_feedback(self, message):
        self.diag.stream('body_raw')
''')
replace('            self.body_wall = time.monotonic()', '''            self.diag.stream('body_accepted')
            self.diag.maximum('body_linear', math.hypot(linear.x, linear.y))
            self.diag.maximum('body_angular', math.sqrt(angular.x**2 + angular.y**2 + angular.z**2))
            self.diag.maximum('body_tilt', math.acos(max(-1, min(1, 1-2*(q.x**2+q.y**2)))))
            self.body_wall = time.monotonic()''')
replace('            try:\n                running =', '''            start = time.monotonic()
            detail = None
            try:
                running =''')
replace('                stamp = time.monotonic() if CONTROLLERS <= running else 0.0\n            except (rospy.ServiceException, rospy.ROSException):\n                stamp = 0.0', '''                stamp = time.monotonic() if CONTROLLERS <= running else 0.0
                if not stamp:
                    detail = {'missing': sorted(CONTROLLERS - running)}
            except (rospy.ServiceException, rospy.ROSException) as ex:
                stamp = 0.0
                detail = {'error': str(ex)}
            self.diag.maximum('controller_rpc_duration', time.monotonic()-start)
            if stamp:
                self.diag.stream('controllers_accepted')
            else:
                self.diag.counts['failed_controller_poll'] += 1
                self.diag.last_bad_poll = detail
''')
replace('        return (self.controller.loop_thread.is_alive()\n                and wall - self.controllers_wall < self.controller_timeout\n                and wall - self.feedback_wall < self.feedback_timeout\n                and wall - self.body_wall < self.feedback_timeout\n                and all(x_joint_control.topics[name].get_num_connections() for name in LEG_NAMES)\n                and wall - self.clock_wall < self.feedback_timeout)', '''        checks = {
            'gait_thread': self.controller.loop_thread.is_alive(),
            'controllers': wall - self.controllers_wall < self.controller_timeout,
            'joint_feedback': wall - self.feedback_wall < self.feedback_timeout,
            'body_feedback': wall - self.body_wall < self.feedback_timeout,
            'joint_connections': all(x_joint_control.topics[name].get_num_connections() for name in LEG_NAMES),
            'clock': wall - self.clock_wall < self.feedback_timeout,
        }
        self.diag.checks = checks
        return all(checks.values())''')
replace("    def stop(self, reason, latch=False):\n", '''    def stop(self, reason, latch=False):
        if reason in ('feedback_fault','clock_reset'):
            self.diag.emit('fault', reason=reason, **self.diag.snapshot())
''')
replace('        healthy = self.healthy(wall)', '''        self.diag.tick(self, wall, sim)
        healthy = self.healthy(wall)''')
probe=r'''
class Diagnostic:
    def __init__(self):
        self.last = {}
        self.maxima = {}
        self.counts = Counter()
        self.checks = {}
        self.last_bad_poll = None
        self.last_clock = None
        self.last_report = 0
        self.node = None
        self.started = False

    def maximum(self, name, value):
        if not self.started:
            return
        if value > self.maxima.get(name, [-float("inf")])[0]:
            self.maxima[name] = [value, time.monotonic()]

    def stream(self, name):
        now = time.monotonic()
        last = self.last.get(name)
        self.last[name] = now
        self.counts[name] += 1
        if last is not None:
            self.maximum(name + '_gap', now - last)

    def clock(self, msg):
        self.stream('clock_raw')
        stamp = msg.clock.to_sec()
        old = self.last_clock
        self.last_clock = stamp
        if old is not None:
            if stamp < old:
                self.emit('raw_clock_regression', previous=old, current=stamp)
            self.maximum('clock_forward_step', stamp-old)

    def emit(self, kind, **fields):
        print('PHASE2R_DIAG ' + json.dumps(dict(kind=kind, wall=time.monotonic(),
              sim=rospy.get_time(), **fields), sort_keys=True), flush=True)

    def snapshot(self):
        node = self.node
        wall = time.monotonic()
        return dict(phase=node.phase, latch=node.latch, source=node.source, checks=self.checks,
                    last_bad_poll=self.last_bad_poll,
                    ages={key:wall-getattr(node,key+'_wall') for key in ('controllers','feedback','body','clock')},
                    standing_age=rospy.get_time()-max(node.joints_not_still,node.body_not_still),
                    missing_connections=sorted(name for name in LEG_NAMES
                      if not x_joint_control.topics[name].get_num_connections()))

    def report(self):
        if self.node is not None:
            self.emit('sample', counts=dict(self.counts), maxima=dict(self.maxima), **self.snapshot())

    def tick(self, node, wall, sim):
        if node.phase == 'idle' and not self.started:
            self.started = True
            self.emit('settled', params=rospy.get_param('~'))
        self.stream('tick')
        if self.started:
            for key in ('controllers','feedback','body','clock'):
                stamp = getattr(node,key+'_wall')
                if stamp:
                    self.maximum(key+'_age_at_tick', wall-stamp)
        if wall-self.last_report >= 5:
            self.last_report = wall
            self.report()


DIAG = Diagnostic()

'''
replace("if __name__ == '__main__':",probe+"if __name__ == '__main__':")
(out/'diagnostic_supervisor.py').write_text(s)
(out/'diagnostic_supervisor.py').chmod(0o755)
gait=(root/'launch/gait.launch').read_text()
gait=gait.replace('name="jethexa_controller" output="screen" required="true">','name="jethexa_controller" output="screen" required="true">',1)
gait=gait.replace('type="motion_supervisor.py"','type="motion_supervisor.py" launch-prefix="'+str(out/'diagnostic_supervisor.py')+'"',1)
(out/'gait.launch').write_text(gait)
for world in ('playroom','realistic_playroom'):
    text=(root/('launch/'+world+'.launch')).read_text()
    (out/(world+'.launch')).write_text(text.replace('$(find toddler_sim)/launch/gait.launch',str(out/'gait.launch')))
