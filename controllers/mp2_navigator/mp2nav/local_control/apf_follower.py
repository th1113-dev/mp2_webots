"""Hybrid follower: APF chasing a carrot on the global path.  [STUDENT -- BONUS]

Make the local controller obstacle-aware: use your
APFPlanner with a carrot a fixed distance ahead on the global path as its
attractive goal, so the robot reacts to the laser scan while the global plan
leads it out of the local minima that defeat pure APF.

Select it with the 'H' key in interactive mode or --follower=apf in batch mode.
"""

import numpy as np
import math
from .base import PathFollower
from ..reactive.apf import APFPlanner


class APFFollower(PathFollower):
    name = "apf"

    def __init__(self, lookahead=0.6, **apf_params):
        super().__init__()
        self.lookahead = lookahead
        self.apf = APFPlanner(**apf_params)

    def reset(self):
        # TODO
        pass

    def compute(self, pose, scan, dt):
        apf_nodes = [0.0]
        apf_waypoint_list = []

        for i in range(len(self.path) - 1): # To compute the time at which we arrive at each node stored in an array "node_times"
            apf_waypoints = np.linspace(self.path[i], self.path[i+1], num = 50)
            apf_waypoints = [tuple(i) for i in apf_waypoints]
            for pt in apf_waypoints:
                apf_waypoint_list.append(pt) # need to add each tuple individually othewise we end up with a list of lists

        for j in reversed(apf_waypoint_list):
            if math.dist(pose[0:2], j) <= self.lookahead:
                carrot = j
                break
        
        return self.apf.compute(pose,scan,carrot)