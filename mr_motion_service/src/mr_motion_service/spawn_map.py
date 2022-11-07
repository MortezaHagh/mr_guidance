#! /usr/bin/env python
import sys
import rospy
import rospkg
from initialize import Initialize
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import Pose, Point, Quaternion
from mr_motion_service.srv import InitRobot, InitRobotRequest



def Spawning(model):
    # # settings
    path_unit = 0.5

    # get data
    init_obj = Initialize(model, path_unit)
    robots_initial = init_obj.robots_initial
    robots_count = init_obj.robots_count
    obstacles = init_obj.obsts

    # ros
    rospack = rospkg.RosPack()
    pkg_path = rospack.get_path('init_sim')

    # spawn_urdf_model service
    print("Waiting for gazebo spawn_urdf_model services for robots...")
    rospy.wait_for_service("gazebo/spawn_urdf_model")
    spawn_robots_servie = rospy.ServiceProxy("gazebo/spawn_urdf_model", SpawnModel)

    # robot file
    with open(pkg_path+'/models/TB3_model_simple.urdf', 'r') as file:
        robot_file = file.read()

    # spawn robots
    name = 'robot'
    reference_frame = 'world'

    for rd in range(robots_count):
        id = init_obj.id[rd]
        model_name = name+str(id)
        robot_namespace = '/r'+str(id)
        # rospy.set_param('tf_prefix', '/r'+str(id))
        spawn_robots_servie(model_name, robot_file, robot_namespace, robots_initial[rd], reference_frame)
        rospy.sleep(0.2)

# # spawn obstacles
# # spawn_sdf_model sercice
# print("Waiting for gazebo spawn_sdf_model services for obstacles...")
# rospy.wait_for_service("gazebo/spawn_sdf_model")
# spawn_obst = rospy.ServiceProxy("gazebo/spawn_sdf_model", SpawnModel)

# # model file
# with open(pkg_path+'/models/cylinder1/model2.sdf', 'r') as file2:
#     model_file = file2.read()

# # spawn models
# name = 'cylinder'
# model_namespace = ''
# reference_frame = 'world'

# for i in range(obstacles['count']):
#     pose = Point(x=obstacles['x'][i], y=obstacles['y'][i], z=0)
#     init_pose = Pose(pose, Quaternion())
#     model_name = name+str(i)
#     spawn_obst(model_name, model_file, model_namespace,
#                init_pose, reference_frame)
#     rospy.sleep(0.2)

