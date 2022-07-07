
class Params(object):
    def __init__(self):
        self.sim_params()
    
    def set_name_space(self, name_space):
        self.name_space = name_space
        self.cmd_topic = name_space+self.cmd_topic
        self.lis_topic = name_space+self.lis_topic
        self.action_name = name_space+self.action_name
        
    # parameters for simulation
    def sim_params(self):
        self.lis_topic = '/odom'
        self.action_name = "/motion_action"
        self.cmd_topic = '/cmd_vel'
        self.path_strategy = "" #summery
        self.angular_max_speed = 0.8 # 0.5
        self.linear_max_speed =  0.2 # 0.15
        self.angular_min_speed = 0.0
        self.linear_min_speed =  0.0
        self.dis_tresh = 0.1
        self.ang_tresh0 = 0.02
        self.ang_tresh1 = 0.2 # 0.2
        self.ang_tresh2 = 0.05 # 0.2
        self.name_space = ''

    # parameters for swimbot
    def swimbot_params(self):
        self.lis_topic = '/t1/odom'
        self.action_name = "/t1/srpp_action_swimbot"
        self.cmd_topic = '/t1/cmd_vel'
        self.path_strategy_short = 1
        self.angular_max_speed = 0.2
        self.linear_max_speed =  0.1
        self.dis_tresh = 0.1
        self.ang_tresh = 0.1
        self.name_space = '/t1'

    # parameters for cynor
    def cynor_params(self):
        self.lis_topic = '/robot_abs_position'
        self.action_name = "srpp_action_cynor"
        self.cmd_topic = '/cmd_vel'
        self.path_strategy_short = 0
        self.angular_max_speed = 0.3
        self.linear_max_speed = 0.3
        self.dis_tresh = 0.10
        self.ang_tresh = 0.05
        self.name_space = 'cynor'

        # self.angular_max_speed = 0.2
        # self.linear_max_speed = 0.3
        # self.dis_tresh = 0.07
        # self.ang_tresh = 0.1