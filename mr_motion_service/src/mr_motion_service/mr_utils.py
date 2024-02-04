import yaml
import json
import numpy
import rospkg
from mrpp_dsl.utils import distance
from mrpp_dsl.model_inputs import ModelInputs


class Settings(object):
    def __init__(self):
        self.map_id = 1
        self.adj_type = '4adj'
        self.dist_type = 'manhattan'
        self.dist_type2 = 'manhattan'
        self.expand_method = 'heading'
        self.res_len = 4
        self.pred_len = 100
        self.edge_time = 6
        self.path_unit = 0.5


class TopNode(object):
    def __init__(self, robot, dist_type2):
        self.node = robot.goal_node
        self.h_cost = distance(
            robot.xs, robot.ys, robot.xt, robot.yt, dist_type2)
        self.key = [self.h_cost, 0]
        self.ind = 0


class Open(object):
    def __init__(self, top_node):
        self.list = [top_node]
        self.count = 1


# ====================================================================================

class NpEncoder(json.JSONEncoder):
    def default(self, obj):
        if isinstance(obj, numpy.integer):
            return int(obj)
        if isinstance(obj, numpy.floating):
            return float(obj)
        if isinstance(obj, numpy.ndarray):
            return obj.tolist()
        return super(NpEncoder, self).default(obj)


def dict_to_json(model, name):
    with open(name+'.json', 'w') as f:
        json.dump(model, f, cls=NpEncoder)
    out = json.dumps(model, cls=NpEncoder)
    return out


def obj_to_json(model, name):
    with open(name+'.json', 'w') as f:
        out = json.dump(model.__dict__, f, cls=NpEncoder)
    out = json.dumps(model.__dict__, cls=NpEncoder)
    return out


def dict_to_yaml(model, name):
    with open(name+'.yaml', 'w') as f:
        yaml.dump(model, f)


def json_to_yaml(json_name, name):
    with open(json_name, 'r') as j:
        json_model = json.load(j)
    with open(name+'.yaml', 'w') as f:
        yaml.dump(json_model, f)


# ====================================================================================

if __name__ == "__main__":
    model = ModelInputs()

    rospack = rospkg.RosPack()
    pkg_path = rospack.get_path('mr_motion_service')

    # to json
    json_model_name = pkg_path + '/config/model_inputs2'
    json_model = obj_to_json(model, json_model_name)
