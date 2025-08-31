from numpy import deg2rad


class SimWorldData(object):
    """Initialize the robots data for the simulation environment.
    """

    # path_unit: float
    # robots_poses: dict
    # robots_count: int
    # ids: list[int]

    def __init__(self, path_unit=0.5):
        self.ids = []
        self.robots_count = 1
        self.robots_poses = []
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
        self.robots_poses = robot_initial
        self.ids = 1

    def multi_custome(self):
        self.robots_count = 3
        xx = [1, 2, 3]
        yy = [1, 2, 3]
        YY = [0, 0, 0]
        ri = {'xyz': [], 'rpy': []}
        robots_poses = [ri.copy() for n in range(self.robots_count)]
        for rd in range(self.robots_count):
            robots_poses[rd]['xyz'] = [xx[rd], yy[rd], 0]
            robots_poses[rd]['rpy'] = [0, 0, deg2rad((YY[rd]))]

        self.robots_poses = robots_poses
        self.ids = [i for i in range(self.robots_count)]
