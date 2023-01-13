import json
import rospkg
import random
from create_model import CreateModel


class Tasks:
    def __init__(self):

        # settings
        N = 22
        name = 'tasks5_22.json'
        
        model = CreateModel(map_id=-1)

        nodes = list(range(model.nodes.count))
        free_nodes = list(set(nodes)-set(model.obst.nodes))
        
        NN = N + 1
        rand_nodes = random.sample(free_nodes, NN)
        rand_x = [model.nodes.x[i] for i in rand_nodes]
        rand_y = [model.nodes.y[i] for i in rand_nodes]

        self.nodes = rand_nodes
        self.x = rand_x
        self.y = rand_y

        final_data = {"nodes": rand_nodes, "x":rand_x, "y": rand_y}

        #
        rospack = rospkg.RosPack()
        pkg_path = rospack.get_path('mr_motion_service')
        save_path = pkg_path + '/config/' + name
        with open(save_path, "w") as outfile:
            json.dump(final_data, outfile, indent=2)
            outfile.write("\n")

        # print(rand_nodes)
        # print(rand_x)
        # print(rand_y)

def load_tasks():
    rospack = rospkg.RosPack()
    pkg_path = rospack.get_path('mr_motion_service')
    save_path = pkg_path + '/config/' + 'tasks.json'
    with open(save_path, "r") as outfile:
        a = json.load(outfile)

if __name__=="__main__":
    
    task = Tasks()
    print(task.nodes)
    print(task.x)
    print(task.y)

    # load_tasks()