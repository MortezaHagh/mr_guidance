import json


class Config:
    def __init__(self, cfg_name=None):
        if cfg_name is None:
            self.config_path = "/home/morteza/mo_ws/src/mr_guidance/mrpp_dsl/Config/config.json"
        else:
            self.config_path = cfg_name

        self.method = "mdsl"
        self.id = 20
        self.map_id = 5
        self.nr = 4
        self.model_ind = 1
        self.adj_type = "4adj"         # 4adj - 8adj
        self.dist_type = "manhattan"   # manhattan - euclidean
        self.dist_type2 = "manhattan"
        self.expand_method = "heading"  # random - heading
        self.res_len = 4
        self.pred_len = 100
        self.pred_len_t = 100
        self.edge_time = 6
        self.path_unit = 1.0  # for mr_motion_srv
        self.simple_case = True
        self.simple_save_name = ""
        self.simple_save_path = ""
        self.save_path = ""
        self.simple_model_path = ""
        self.model_base_name = ""
        self.model_folder_name = ""
        self.model_path = ""
        self.max_time = 60
        self.min_n_robots = None
        self.max_n_robots = None
        self.model_min_id = None
        self.model_max_id = None

        self.load_json()

    def load_json(self):
        with open(self.config_path, "r") as f:
            configs = json.load(f)
        self.method = configs["method"]
        self.id = configs["id"]
        self.map_id = configs["map_id"]
        self.nr = configs["nr"]
        self.model_ind = configs["model_ind"]
        self.adj_type = configs["adj_type"]
        self.dist_type = configs["dist_type"]
        self.dist_type2 = configs["dist_type2"]
        self.expand_method = configs["expand_method"]
        self.res_len = configs["res_len"]
        self.pred_len = configs["pred_len"]
        self.pred_len_t = configs["pred_len_t"]
        self.edge_time = configs["edge_time"]
        self.path_unit = configs["path_unit"]
        self.simple_case = configs["simple_case"]
        self.simple_save_name = configs["simple_save_name"]
        self.simple_save_path = configs["simple_save_path"]
        self.save_path = configs["save_path"]
        self.simple_model_path = configs["simple_model_path"]
        self.model_base_name = configs["model_base_name"]
        self.model_folder_name = configs["model_folder_name"]
        self.model_path = configs["model_path"]
        self.max_time = configs["max_time"]
        self.min_n_robots = configs["min_n_robots"]
        self.max_n_robots = configs["max_n_robots"]
        self.model_min_id = configs["model_min_id"]
        self.model_max_id = configs["model_max_id"]
