import json


class Config:
    def __init__(self):
        self.adj_type = "4adj"         # 4adj - 8adj
        self.dist_type = "manhattan"   # manhattan - euclidean
        self.dist_type2 = "manhattan"
        self.expand_method = "heading"  # random - heading
        self.res_len = 4
        self.pred_len = 100
        self.edge_time = 6
        self.map_id = 5
        self.save_path = ""
        self.save_name = ""
        self.method = "mdsl"
        self.id = 20

        self.load_json()

    def load_json(self):
        config_path = "/home/piotr/mori_ws/src/mr_guidance/mrpp_dsl/Config/config.json"
        with open(config_path, "r") as f:
            configs = json.load(f)
        self.adj_type = configs["adj_type"]
        self.dist_type = configs["dist_type"]
        self.dist_type2 = configs["dist_type2"]
        self.expand_method = configs["expand_method"]
        self.res_len = configs["res_len"]
        self.pred_len = configs["pred_len"]
        self.edge_time = configs["edge_time"]
        self.map_id = configs["map_id"]
        self.save_path = configs["save_path"]
        self.save_name = configs["save_name"]
        self.method = configs["method"]
        self.id = configs["id"]
