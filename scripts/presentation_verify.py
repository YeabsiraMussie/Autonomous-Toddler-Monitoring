#!/usr/bin/env python3
"""Observe three presentation cycles. No motion messages are published."""
import json
import math
import sys
import time
from pathlib import Path

import rosgraph
import rospy
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_msgs.msg import TFMessage


def wait(test, limit):
    deadline = time.monotonic() + limit
    while time.monotonic() < deadline and not rospy.is_shutdown():
        if test():
            return
        time.sleep(.10)
    raise RuntimeError('Timed out waiting for a presentation milestone')


def main():
    out = Path(sys.argv[1])
    rospy.init_node('presentation_verifier', anonymous=True)
    data, tf = {}, {}
    def observe(message, name):
        data[name] = message

    def tf_edges(message):
        for t in message.transforms:
            tf[(t.header.frame_id, t.child_frame_id)] = message._connection_header['callerid']

    subs = [rospy.Subscriber(topic, cls, observe, key, queue_size=1) for key, topic, cls in [
        ('state', '/presentation/state', String), ('models', '/gazebo/model_states', ModelStates),
        ('motion', '/motion/status', String), ('candidate', '/presentation/candidate_path', RosPath),
        ('global', '/move_base/global_costmap/costmap', OccupancyGrid),
        ('local', '/move_base/local_costmap/costmap', OccupancyGrid)]]
    subs.append(rospy.Subscriber('/tf', TFMessage, tf_edges, queue_size=10))
    for name in ('/presentation/play', '/presentation/reset', '/motion/authorize_manual'):
        rospy.wait_for_service(name, timeout=85)
    wait(lambda: all(x in data for x in ('state', 'models', 'motion', 'global', 'local')), 20)
    state = lambda: json.loads(data['state'].data)

    def body(key):
        model = data['models']
        p = model.pose[model.name.index(key)]
        q = p.orientation
        return [p.position.x, p.position.y, math.atan2(2*(q.w*q.z+q.x*q.y),
                                                      1-2*(q.y*q.y+q.z*q.z))]

    publishers, subscribers, _ = rosgraph.Master(rospy.get_name()).getSystemState()
    publishers, subscribers = dict(publishers), dict(subscribers)
    assert publishers['/presentation/candidate_path'] == ['/presentation']
    for topic, nodes in publishers.items():
        assert '/move_base' not in nodes or 'cmd_vel' not in topic or topic == '/phase6/diagnostic/cmd_vel'
    assert '/jethexa_controller' not in subscribers.get('/phase6/diagnostic/cmd_vel', [])
    assert tf[('map', 'odom')] == '/amcl'
    assert not rospy.ServiceProxy('/motion/authorize_manual', Trigger)().success
    assert not rospy.ServiceProxy('/motion/authorize_navigation', Trigger)().success
    play = rospy.ServiceProxy('/presentation/play', SetBool)
    reset = rospy.ServiceProxy('/presentation/reset', Trigger)
    reports = []
    for i in range(int(sys.argv[2]) if len(sys.argv) > 2 else 3):
        reset()
        wait(lambda: state()['elapsed_sim_s'] == 0 and
             math.hypot(body('phase9a2_visual_child')[0]-.25, body('phase9a2_visual_child')[1]-.30) < .01, 6)
        initial = state()
        duration = initial['duration_sim_s']
        start = body('jethexa')
        first_yaw = initial['reference_yaw_rad']
        reference_excursion = 0.
        child_path = 0.
        child_previous = body('phase9a2_visual_child')[:2]
        child_max_step = 0.
        max_travel = max_yaw = 0.
        started = time.monotonic()
        assert play(True).success
        paused = False
        while state()['elapsed_sim_s'] < duration and time.monotonic() - started < 125:
            obs = state()
            assert obs['healthy_idle'], obs
            current = body('jethexa')
            child = body('phase9a2_visual_child')[:2]
            step = math.hypot(child[0]-child_previous[0], child[1]-child_previous[1])
            child_path += step
            child_max_step = max(child_max_step, step)
            child_previous = child
            if first_yaw is not None:
                angle = obs['reference_yaw_rad'] - first_yaw
                reference_excursion = max(reference_excursion, abs(math.atan2(math.sin(angle), math.cos(angle))))
            max_travel = max(max_travel, math.hypot(current[0]-start[0], current[1]-start[1]))
            angle = current[2]-start[2]
            max_yaw = max(max_yaw, abs(math.atan2(math.sin(angle), math.cos(angle))))
            if i == 0 and not paused and obs['elapsed_sim_s'] > 10:
                play(False)
                wait(lambda: not state()['playing'], 3)
                frozen = state()['elapsed_sim_s']
                time.sleep(.5)
                assert state()['elapsed_sim_s'] == frozen
                assert play(True).success
                paused = True
            if i == 0 and 10.5 < obs['elapsed_sim_s'] < 12:
                (out/'capture-now').touch()
            time.sleep(.05)
        final = state()
        checked = len(final['plans']) == 2 and all(p['displayed'] for p in final['plans'])
        report = dict(cycle=i+1, elapsed_wall_s=time.monotonic()-started, child_end=body('phase9a2_visual_child'),
                      child_path_m=child_path, largest_sampled_child_step_m=child_max_step,
                      max_illustrative_yaw_change_rad=reference_excursion,
                      max_body_xy_m=max_travel, max_abs_body_yaw_rad=max_yaw, timeline=final,
                      costmap_frames={key:data[key].header.frame_id for key in ('global','local')},
                      localization_tf=tf[('map','odom')], final_path_points=len(data['candidate'].poses),
                      tested_pause=paused, both_plans_accepted=checked)
        reports.append(report)
        (out/'cycles.json').write_text(json.dumps(reports, indent=2)+'\n')
        print(json.dumps(report), flush=True)
        assert final['elapsed_sim_s'] == duration and max_travel < .02 and max_yaw < .10
        assert checked and .83 < child_path < .88, report
        if first_yaw is not None:
            assert reference_excursion > .20, report
        assert data['candidate'].header.frame_id == 'map' and data['candidate'].poses


if __name__ == '__main__':
    main()
