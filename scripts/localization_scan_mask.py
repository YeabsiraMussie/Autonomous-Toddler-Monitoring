#!/usr/bin/env python3
"""Simulator diagnostic that removes a fixed forward sector from AMCL input."""
import math
import rospy
from sensor_msgs.msg import LaserScan


def main():
    rospy.init_node('localization_scan_mask')
    half_angle = math.radians(rospy.get_param('~half_angle_deg'))
    if not 0 < half_angle < math.pi:
        raise ValueError('Mask half angle must be between 0 and 180 degrees')
    publisher = rospy.Publisher('/phase5/masked_scan',LaserScan,queue_size=1)

    def mask(scan):
        if scan._connection_header.get('callerid') != '/gazebo':
            return
        scan.ranges = [float('nan') if abs((scan.angle_min+i*scan.angle_increment+math.pi) %
                         (2*math.pi)-math.pi) <= half_angle else r for i,r in enumerate(scan.ranges)]
        publisher.publish(scan)

    subscriber = rospy.Subscriber('/scan',LaserScan,mask,queue_size=1)
    rospy.spin()
    subscriber.unregister()


if __name__=='__main__':
    main()
