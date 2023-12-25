import os
import csv
import time
import pandas as pd
import multiprocessing
from copy import deepcopy
from mrpp_dsl.config import Config
from mrpp_dsl.mrpp_class_base import MRPP  # mrpp_class_time mrpp_class_base
from mrpp_dsl.evaluate import Evaluate, init_record
from mrpp_dsl.create_mrdsl_model import CreateDstarLiteModel


def mrpp(settings):
    model = CreateDstarLiteModel(settings)
    model_i = deepcopy(model)
    mrpp_obj = MRPP(model)
    eval_obj = Evaluate(mrpp_obj, settings, model_i)


def run_method_batch():

    # setting
    settings = Config()

    #
    sleep_time = 1
    timeout_s = settings.max_time

    # # save_path
    # save_base_path = settings.save_path
    # save_base_path = os.path.join(save_base_path, settings.model_folder_name)

    # # model_path
    # model_base_path = os.path.join(settings.model_path, settings.model_folder_name)
    # model_base_path = os.path.join(model_base_path, settings.model_base_name)

    n_robots = list(range(settings.min_n_robots, settings.max_n_robots, 5))
    min_ind = settings.model_min_id
    max_ind = settings.model_max_id

    # nr loop
    for nr in n_robots:
        #
        settings.nr = nr
        # settings.save_path = save_base_path
        settings.save_name = "n_" + str(nr) + ".csv"
        prev_save_name = "n_" + str(nr-5) + ".csv"
        new_save_name = "n_" + str(nr) + ".csv"

        #
        # if nr > 5:
        #     prev_save_path = os.path.join(save_base_path, prev_save_name)
        #     new_save_path = os.path.join(save_base_path, new_save_name)
        #     prev_df = pd.read_csv(prev_save_path)
        #     if prev_df.shape[0] <= 1:
        #         prev_df.to_csv(new_save_path, index=False)
        #         continue
        #

        # filename = os.path.join(settings.save_path, settings.save_name)
        # with open(filename, 'w+', newline='') as file:
        #     writer = csv.writer(file)
        #     writer.writerow(
        #         ["id", "method", "succ", "nr", "max_indep", "max_steps", "total_steps", "proc_time",
        #             "n_expanded_1", "n_expanded_2", "n_expanded_3", "n_unique", "n_opened", "n_reopened",
        #             "n_final_open", "n_closed"])

        # init record
        init_record(settings)

        # model id loop
        for i in range(min_ind, max_ind+1):
            print("model: ", i,  " ============================= ")
            # settings.model_path = model_base_path + str(i) + ".json"
            settings.model_ind = i

            # mrpp
            p = multiprocessing.Process(target=mrpp, name="myTarget", args=(settings,))
            p.start()
            start_time = time.process_time()
            t_stop = 0
            dt = 0

            while p.is_alive():
                if dt > timeout_s:
                    p.kill()
                    break
                time.sleep(sleep_time)
                t_stop += (time.process_time() + sleep_time)
                dt = t_stop - start_time

            while p.is_alive():
                p.kill()
                time.sleep(sleep_time)

            # p.kill()
            # p.close()


if __name__ == "__main__":
    run_method_batch()
