

class ModelInputs():
    def __init__(self, map_id=1):
        print("Inputs for creating model")

        if map_id == 1:
            self.map1()

    def map1(self):

        # area
        lim = 13
        self.lim = lim
        self.x_min = 0
        self.y_min = 0
        self.x_max = lim
        self.y_max = lim

        # obstacles
        xc1 = [3, 3, 5, 5, 7, 7, 9, 9, 11, 11]
        yc1 = [3, 5, 3, 5, 3, 5, 3, 5, 3, 5]

        xc2 = xc1*2
        yc2 = yc1 + [y+6 for y in yc1]

        self.x_obst = xc2
        self.y_obst = yc2

        # robots
        self.robot_count = 0
