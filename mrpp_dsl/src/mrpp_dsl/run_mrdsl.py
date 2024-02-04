#! /usr/bin/env python

# mrpp_class_time, mrpp_class_base
from mrpp_dsl.mrpp_class_time import MRPP
from copy import deepcopy
from config import Config
from evaluate import Evaluate
from save_plot_results import save_plot_results
from create_mrdsl_model import CreateDstarLiteModel


# model
settings = Config()
model = CreateDstarLiteModel(settings)
model_i = deepcopy(model)

# # mrpp dstar lite
# [paths, iters_proc_time] = main(model)
mrpp_obj = MRPP(model)

# evaluate
eval_obj = Evaluate(mrpp_obj, settings, model_i)

# plot - print - save results
save_plot_results(model_i, eval_obj)
