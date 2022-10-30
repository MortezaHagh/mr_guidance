import rospy
import actionlib
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid 

class GVHandler(object):
    def __init__(self, gv, model):
        self.GV = gv
        self.lock = False

        # gv publisher
        map = OccupancyGrid()
        map.header.frame_id = "map"
        map.info.width = model.map.nx
        map.info.height = model.map.ny    
        map.info.origin.position = Point(-0.25,-0.25,0) 
        map.info.origin.orientation.w = 1
        map.info.resolution = 0.5
        msize = model.map.nx * model.map.ny
        maplist = [2 for i in range(msize)]
        map.data = maplist
        self.map = map
        self.map_pub = rospy.Publisher("/map", OccupancyGrid, queue_size=10)

        

    def pub_gv(self):
        for i, m in enumerate(self.GV):
            if m==-1:
                self.map.data[i]=100
            elif m==0:
                self.map.data[i]=0
            else:
                self.map.data[i] = (m+1)*10

        self.map_pub.publish(self.map)