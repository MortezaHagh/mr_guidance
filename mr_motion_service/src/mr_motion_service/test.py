#! /usr/bin/env python

import rospy
import numpy as np
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid 


rospy.init_node("map_pub")

# gv publisher
map = OccupancyGrid()
map.header.frame_id = "map"
map.info.width = 15
map.info.height = 15    
map.info.origin.position = Point(0,0,0) 
map.info.origin.orientation.w = 1
map.info.resolution = 0.5

msize = 15 * 15
maplist = [50 for i in range(msize)]
map.data = maplist

map_pub = rospy.Publisher("/map", OccupancyGrid, queue_size=10)
while not rospy.is_shutdown():
    map_pub.publish(map)
    rospy.sleep(0.1)