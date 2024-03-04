import rospy
from copy import deepcopy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid


class GVMap(object):
    def __init__(self, gv, model):

        rate = rospy.Rate(5)
        self.GV = gv
        self.lock = False
        self.model = model

        # gv publisher
        map = OccupancyGrid()
        map.header.frame_id = "map"
        map.info.width = model.map.nx
        map.info.height = model.map.ny
        map.info.origin.position = Point(-0.25, -0.25, 0)
        map.info.origin.orientation.w = 1
        map.info.resolution = 0.5
        msize = model.map.nx * model.map.ny
        maplist = [2 for i in range(msize)]
        map.data = maplist
        back_map = deepcopy(map)
        self.map = map
        self.back_map_pub = rospy.Publisher("/back_map", OccupancyGrid, queue_size=10)
        self.map_pub = rospy.Publisher("/map", OccupancyGrid, queue_size=10)

        # background map
        for i, m in enumerate(self.GV):
            if m == -1:
                back_map.data[i] = 100
            elif m == 0:
                back_map.data[i] = 0

        while (self.back_map_pub.get_num_connections() < 1):
            rospy.loginfo("GVHandler: waiting for back_map listenner!")
            rate.sleep()
        self.back_map_pub.publish(back_map)

        # publish map
        self.pub_gv_map()

    def pub_gv_map(self):
        count = self.model.robot_count
        step = 100/(count+2)
        for i, m in enumerate(self.GV):
            if m == -1:
                pass
                # self.map.data[i] = 100
            elif m == 0:
                self.map.data[i] = 0
            else:
                self.map.data[i] = int(round((self.model.GVcolor[i]+1)*step))

        self.map_pub.publish(self.map)
