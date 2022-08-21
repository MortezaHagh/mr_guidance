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
