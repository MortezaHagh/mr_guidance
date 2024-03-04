import os
import sys
import csv
import json
import pandas as pd
from mrpp_dsl.config import Config
from run_method_batch import run_method_batch
from process_resutls import compute_mean_results


class ManageMethods:
    def __init__(self):

        # preallocation
        self.mean_fields = None
        self.mean_datas = []
        self.data_frames = []
        self.csv_data_paths = []

        # methods and fields
        self.method_names = ["mdsl-t"]

        # self.fields = ["id", "method", "succ", "nr", "max_indep", "max_steps", "total_steps", "proc_time",
        #                "n_expanded_1", "n_expanded_2", "n_expanded_3", "n_unique", "n_opened", "n_reopened",
        #                "n_final_open", "n_closed"]

        self.fields = ["id", "method", "succ", "nr", "max_indep", "max_steps", "total_steps", "proc_time",
                       "t_time_steps", "m_i_p_time", "total_smoothness", "total_turns", "total_length"]

        # paths
        script_path = os.path.dirname(os.path.abspath(sys.argv[0]))
        base_path = script_path
        self.setting_path = ""
        self.setting_batch_path = "/home/morteza/mo_ws/src/mr_guidance/mrpp_dsl/Config/config.json"
        self.script_path = script_path
        self.base_path = base_path
        self.results_mean_path = "/home/morteza/mo_ws/src/mr_guidance/mrpp_dsl/Data/Results"

    def set_settings_batch(self):
        settings = Config()
        self.settings = settings

    def handler_run_batch(self):
        run_method_batch()

    def process_results(self):

        self.set_settings_batch()
        save_base_path = os.path.join(self.settings.save_path, self.settings.model_folder_name)

        n_tests = 50
        nr_v = [2, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70]
        success_datas = {m: [] for m in self.method_names}
        mean_datas_all = []

        for nr in nr_v:
            csv_file_path = os.path.join(save_base_path, "n_"+str(nr))

            data_frames = []
            mean_datas = []
            csv_data_paths = []

            # compute mean data

            mean_fields, mean_data, data_frame = compute_mean_results(
                filename=csv_file_path, failed=False, nr=nr, method_name=self.settings.method,
                method_id=self.settings.id, fields=self.fields, n_tests=n_tests)
            csv_data_paths.append(csv_file_path+".csv")
            mean_datas.append(mean_data)
            data_frames.append(data_frame)
            mean_datas_all.append(mean_datas)

            self.csv_data_paths = csv_data_paths
            self.mean_datas = mean_datas
            self.mean_fields = mean_fields
            self.data_frames = data_frames
            success_datas["mdsl-t"].append(mean_data[-1])

            # all mean data
            new_filename = os.path.join(self.results_mean_path, self.settings.model_folder_name)
            new_filename = os.path.join(new_filename, "mean_data_n_" + str(nr))
            with open(new_filename+".csv", 'w') as csvfilew:
                csvwriter = csv.writer(csvfilew)
                csvwriter.writerow(mean_fields)
                csvwriter.writerows(mean_datas)

        # mean data all
        new_filename = os.path.join(self.results_mean_path, "mean_data_all" + ".csv")
        with open(new_filename, 'w') as csvfilew:
            csvwriter = csv.writer(csvfilew)
            csvwriter.writerow(mean_fields)
            for md in mean_datas_all:
                csvwriter.writerows(md)

        # succ data
        new_filename = os.path.join(self.results_mean_path, "succ_data" + ".csv")
        df = pd.DataFrame.from_dict(success_datas, orient='columns')
        new_row_indices = [str(n) for n in nr_v]
        df = df.set_index(pd.Index(new_row_indices))
        df.to_csv(new_filename)


mh = ManageMethods()
# mh.handler_run_batch()
mh.process_results()
