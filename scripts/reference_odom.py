#!/usr/bin/env python
"""Publish model ground truth for comparison, without broadcasting any TF."""
import rospy
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import Odometry


def publish_reference(states, publisher):
    if 'jethexa' not in states.name or rospy.Time.now() == rospy.Time():
        return
    index = states.name.index('jethexa')
    reference = Odometry()
    reference.header.stamp = rospy.Time.now()
    reference.header.frame_id = 'gazebo_world'
    reference.child_frame_id = 'jethexa_gazebo_model'
    reference.pose.pose = states.pose[index]
    # ModelStates twist is in world coordinates. Rotate into the child frame.
    q = reference.pose.pose.orientation
    for field in ('linear', 'angular'):
        vector = getattr(states.twist[index], field)
        # Quaternion inverse rotation expressed with two cross products.
        ax, ay, az = -q.x, -q.y, -q.z
        tx = 2 * (ay * vector.z - az * vector.y)
        ty = 2 * (az * vector.x - ax * vector.z)
        tz = 2 * (ax * vector.y - ay * vector.x)
        result = getattr(reference.twist.twist, field)
        result.x = vector.x + q.w * tx + ay * tz - az * ty
        result.y = vector.y + q.w * ty + az * tx - ax * tz
        result.z = vector.z + q.w * tz + ax * ty - ay * tx
    publisher.publish(reference)


if __name__ == '__main__':
    rospy.init_node('gazebo_reference_odom')
    pub = rospy.Publisher('/simulation/ground_truth/odom', Odometry, queue_size=1)
    rospy.Subscriber('/gazebo/model_states', ModelStates, publish_reference, pub, queue_size=1)
    rospy.spin()
