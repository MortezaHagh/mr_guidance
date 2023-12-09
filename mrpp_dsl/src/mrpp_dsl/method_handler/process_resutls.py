import csv
import copy
import pandas as pd

# self.fields = ["id", "method", "succ", "nr", "max_indep", "max_steps", "total_steps", "proc_time",
#                        "t_time_steps", "m_i_p_time", "total_smoothness", "total_turns", "total_length"]


def compute_mean_results(
        filename=None, failed=False, nr=None, method_name=None, method_id=None, fields=None, n_tests=None,):

    #
    n_tests = n_tests
    fields = copy.deepcopy(fields)

    # fields ids
    i_id = fields.index("id")
    i_method = fields.index("method")
    i_succ = fields.index("succ")
    i_nr = fields.index("nr")
    i_max_indep = fields.index("max_indep")
    i_max_steps = fields.index("max_steps")
    i_total_steps = fields.index("total_steps")
    i_proc_time = fields.index("proc_time")

    i_t_time_steps = fields.index("t_time_steps")
    i_m_i_p_time = fields.index("m_i_p_time")
    i_total_smoothness = fields.index("total_smoothness")
    i_total_turns = fields.index("total_turns")
    i_total_length = fields.index("total_length")

    # i_n_expanded_1 = fields.index("n_expanded_1")
    # i_n_expanded_2 = fields.index("n_expanded_2")
    # i_n_expanded_3 = fields.index("n_expanded_3")
    # i_n_unique = fields.index("n_unique")
    # i_n_opened = fields.index("n_opened")
    # i_n_reopened = fields.index("n_reopened")
    # i_n_final_open = fields.index("n_final_open")
    # i_n_closed = fields.index("n_closed")

    # numeric_inds = [i_max_indep, i_max_steps, i_total_steps, i_proc_time, i_n_expanded_1, i_n_expanded_2,
    #                 i_n_expanded_3, i_n_unique, i_n_opened, i_n_reopened, i_n_final_open, i_n_closed]

    numeric_inds = [i_max_indep, i_max_steps, i_total_steps, i_proc_time, i_t_time_steps, i_m_i_p_time,
                    i_total_smoothness, i_total_turns, i_total_length]

    #
    new_fields = fields
    new_fields.append("succ_perc")
    i_n_succ = len(new_fields)-1

    #
    n_succ = 0
    mean_data = [0 for i in new_fields]
    mean_data[i_id] = method_id
    mean_data[i_method] = method_name
    mean_data[i_nr] = nr
    mean_data[i_n_succ] = 0

    is_file = True
    try:
        # read file
        df = pd.read_csv(filename + ".csv")
        rows = []
        with open(filename + ".csv", 'r') as csvfile:
            csvreader = csv.reader(csvfile)
            fields_ = next(csvreader)
            for row in csvreader:
                rows.append(row)
    except:
        is_file = False
        df = pd.DataFrame(mean_data, columns=new_fields)

    if is_file:
        # method id and name
        rr = rows.pop(0)
        method_id = float(rr[i_id])
        method_name = rr[i_method]

        #
        any_succ = False
        succ_inds = []
        if (len(rows) > 0):
            for i, r in enumerate(rows):
                if r[i_succ] == "True":
                    any_succ = True
                    n_succ += 1
                    succ_inds.append(i)

        if any_succ:
            for s_ind in succ_inds:
                for num_ind in numeric_inds:
                    mean_data[num_ind] += float(rows[s_ind][num_ind])

            for num_ind in numeric_inds:
                if num_ind == i_proc_time:
                    mean_data[num_ind] = round(mean_data[num_ind] / n_succ, 4)
                else:
                    mean_data[num_ind] = round(mean_data[num_ind] / n_succ, 2)

            mean_data[i_n_succ] = n_succ/n_tests

    # # final
    # new_filename = filename + "_mean"
    # with open(new_filename+".csv", 'w') as csvfilew:
    #     csvwriter = csv.writer(csvfilew)
    #     csvwriter.writerow(new_fields)
    #     csvwriter.writerow(mean_data)

    return new_fields, mean_data, df
