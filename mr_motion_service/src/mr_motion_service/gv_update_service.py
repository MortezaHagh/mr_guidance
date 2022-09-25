#! /usr/bin/env python

# pyright: reportMissingImports=false

import rospy
from mr_motion_service.srv import GVUpdate, GVUpdateResponse
from mr_motion_service.srv import UpdateVector, UpdateVectorRequest


class GVUpdateService(object):
    def __init__(self, name, up_vector_common):

        # attributes
        self.ids = []
        self.count = 0
        self.clients = {}
        self.resp = GVUpdateResponse()
        self.upv_req = UpdateVectorRequest()
        self.service_name = name  # "/update_GV"
        self.up_vector_common = up_vector_common

        # service server /update_GV
        self.service = rospy.Service(
            self.service_name, GVUpdate, self.service_callback)
        print("GV update Service Server (update_GV) is created. ")

    # ------------------------add_robot-------service_callback-------------------------------- #

    def add_robot(self, id, ns):
        self.count += 1
        self.ids.append(id)
        rospy.wait_for_service(ns+self.up_vector_common)
        self.clients[id] = rospy.ServiceProxy(
            ns+self.up_vector_common, UpdateVector)

    def service_callback(self, req):
        print(self.service_name + " is called by /r" + str(req.id))

        id = req.id
        nodes = req.nodes
        self.upv_req.nodes = nodes

        targets = [i for i in self.ids if i != id]

        for r in targets:
            self.clients[r](self.upv_req)

        self.resp.success = True
        return self.resp
