#!/usr/bin/env python3
"""Drop temporary Gazebo spheres above and underneath the activity table."""
import argparse
import json
from pathlib import Path
import time

import rospy
from gazebo_msgs.srv import DeleteModel, GetModelState, SpawnModel
from geometry_msgs.msg import Pose

SDF = """<sdf version="1.6"><model name="test_ball"><link name="probe">
  <inertial><mass>0.03</mass><inertia>
    <ixx>0.0000048</ixx><iyy>0.0000048</iyy><izz>0.0000048</izz>
  </inertia></inertial>
  <collision name="sphere"><geometry><sphere><radius>0.02</radius></sphere></geometry></collision>
  </link></model></sdf>"""


def run(output):
    rospy.init_node('phase2r_contact_probe')
    if not rospy.get_param('/use_sim_time',False):
        raise RuntimeError('Simulation time is required')
    spawn = rospy.ServiceProxy('/gazebo/spawn_sdf_model',SpawnModel)
    delete = rospy.ServiceProxy('/gazebo/delete_model',DeleteModel)
    state = rospy.ServiceProxy('/gazebo/get_model_state',GetModelState)
    probes = [('above_top',1.85,-.71,.72,.52),('below_top',1.85,-.62,.28,.02),
              ('rug_floor',-.30,.19,.28,.02)]
    result = {}
    for label,x,y,z,expected in probes:
        name = 'phase2r_contact_' + label
        pose = Pose()
        pose.position.x,pose.position.y,pose.position.z = x,y,z
        pose.orientation.w = 1
        response = spawn(name,SDF,'',pose,'world')
        if not response.success:
            raise RuntimeError(response.status_message)
        try:
            until = rospy.get_time()+1.5
            deadline = time.monotonic()+15
            while rospy.get_time()<until and time.monotonic()<deadline:
                time.sleep(.05)
            measured = state(name,'world')
            if not measured.success:
                raise RuntimeError(measured.status_message)
            actual = measured.pose.position.z
            result[label] = dict(initial_z_m=z,expected_z_m=expected,settled_z_m=actual,
                                 vertical_speed_mps=measured.twist.linear.z,
                                 passed=abs(actual-expected)<.006 and
                                        abs(measured.twist.linear.z)<.02)
        finally:
            delete(name)
    output.write_text(json.dumps(result,indent=2,sort_keys=True)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    run(parser.parse_args().output)
