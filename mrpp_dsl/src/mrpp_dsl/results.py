import json
import numpy


class NpEncoder(json.JSONEncoder):
    def default(self, obj):
        if isinstance(obj, numpy.integer):
            return int(obj)
        if isinstance(obj, numpy.floating):
            return float(obj)
        if isinstance(obj, numpy.ndarray):
            return obj.tolist()
        return super(NpEncoder, self).default(obj)


def results(model):
    with open('jsonObst.json', 'w') as f:
        jsonObst = json.dump(model.obst.__dict__, f, cls=NpEncoder)

    jsonRobots = [{"xs": r.xs, "ys": r.ys, "heading": r.heading}
                  for r in model.robots]
    with open('jsonRobots.json', 'w') as f:
        jsonRobots = json.dump(jsonRobots, f, cls=NpEncoder)

    return jsonRobots, jsonObst
