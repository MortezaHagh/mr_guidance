import os
import sys
import csv
import json
import pandas as pd


def add_new_column(base_file_path, name):
    file_path = base_file_path + name
    u_file_path = base_file_path + "u_" + name
    df = pd.read_csv(file_path + ".csv", index_col=0)
    # change the name of the  column at 0 to "nr"
    df.rename(columns={0: "nr"})

    # add a column with name "mr" to the enad of the data fram and save it in csv file
    df['HIMRPP'] = ""
    df.to_csv(u_file_path + ".csv")


if __name__ == "__main__":
    files = ["z_max_steps", "z_proc_time", "z_succ_perc", "z_total_steps"]
    base_file_path = "/home/piotr/mori_ws/src/mr_guidance/mrpp_dsl/Data/Results_Paper/Model_30x34/MRPP_Results/"
    for f in files:
        add_new_column(base_file_path, f)
