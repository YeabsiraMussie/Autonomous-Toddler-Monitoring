#!/usr/bin/env python3
"""Protect saved unknown cells in the diagnostic planning costmaps."""
import rospy
from nav_msgs.msg import OccupancyGrid


def main():
    rospy.init_node('navigation_map')
    publisher=rospy.Publisher('/phase6/planning_map',OccupancyGrid,queue_size=1,latch=True)

    def mask(msg):
        msg.data=[100 if v<0 else v for v in msg.data]
        publisher.publish(msg)

    subscriber=rospy.Subscriber('/map',OccupancyGrid,mask,queue_size=1)
    rospy.spin()
    subscriber.unregister()


if __name__=='__main__':
    main()
