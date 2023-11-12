from numpy import deg2rad


class Initialize(object):

    def __init__(self, path_unit=0.5):
        self.id = []
        self.robots_count = 1
        self.robots_data = []
        self.robots_initial = []
        self.path_unit = path_unit
        self.multi_custome()

    def single_custome(self):
        x = 1
        y = 1
        z = 0.0
        R = 0.0
        P = 0.0
        Y = deg2rad(0)
        robot_initial = {'xyz': [x, y, z], 'rpy': [R, P, Y]}
        self.robots_initial = robot_initial
        self.id = 1

    def multi_custome(self):
        self.robots_count = 3
        xx = [1, 2, 3]
        yy = [1, 2, 3]
        YY = [0, 0, 0]
        ri = {'xyz': [], 'rpy': []}
        robots_initial = [ri.copy() for n in range(self.robots_count)]
        for rd in range(self.robots_count):
            robots_initial[rd]['xyz'] = [xx[rd], yy[rd], 0]
            robots_initial[rd]['rpy'] = [0, 0, deg2rad((YY[rd]))]

        self.robots_initial = robots_initial
        self.id = [i for i in range(self.robots_count)]
