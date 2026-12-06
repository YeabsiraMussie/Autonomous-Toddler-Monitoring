#!/usr/bin/env python3
"""Relay LiDAR for planning and support controlled loss/dropout experiments."""
import rospy
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool, SetBoolResponse


def main():
    rospy.init_node('navigation_scan')
    mode = rospy.get_param('~mode', 'live')
    if mode not in ('live', 'off', 'stale'):
        raise ValueError('Unknown scan mode')
    enabled = [mode != 'off']
    publisher = rospy.Publisher('/phase6/obstacle_scan', LaserScan, queue_size=2)

    def relay(scan):
        if enabled[0]:
            if mode == 'stale':
                scan.header.stamp -= rospy.Duration.from_sec(min(2., scan.header.stamp.to_sec()))
            age = (rospy.Time.now()-scan.header.stamp).to_sec()
            if not -.05 <= age <= .45:
                return
            publisher.publish(scan)

    def enable(request):
        enabled[0] = request.data
        return SetBoolResponse(True, 'Planning LiDAR relay updated')

    subscriber = rospy.Subscriber(rospy.get_param('~source'), LaserScan, relay, queue_size=2)
    service = rospy.Service('/phase6/enable_scan', SetBool, enable)
    rospy.spin()
    service.shutdown()
    subscriber.unregister()


if __name__ == '__main__':
    main()
