# multi robot path planning simulation

- my_mpp_1: main package
- my_spp_p3: same as my_mpp_1 but with parameter server
- path planning algorithm: my mrpp_mh (based on AStar)

## mrpp_mh

- multi robot path planning
- global planning
- discrete environment
- based on Astar
- with time parameter
- simultaneously for multi robots systems

## Functions of my_mpp_1

- main
- RobotPath_m1
- my_client
- my_server_3_po: pointop, WayPointsTrack
- my_pointop_topic, uses **topic** (odom, ...)

## parameters

- path_unit = 0.4
- path_strategy_short = 1
- linear_max_speed = 0.25
- angular_max_speed = 0.5
- cmd_topic = '/cmd_vel'
- action_name = "mrpp_action"
- lis_topic = '/odom'  # odom or /robot_abs_position

## launch file: multi_tb3_world03.launch

launches 4 robots in the world_03

each robot in a name_space like /t1/...
