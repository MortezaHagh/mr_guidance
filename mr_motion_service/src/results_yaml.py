import yaml
import json
import numpy


def dict_to_yaml(model, name):
    with open(name+'.yaml', 'w') as f:
        yaml.dump(model, f)


def json_to_yaml(json_name, name):
    with open(json_name, 'r') as j:
        json_model = json.load(j)
    with open(name+'.yaml', 'w') as f:
        yaml.dump(json_model, f)
