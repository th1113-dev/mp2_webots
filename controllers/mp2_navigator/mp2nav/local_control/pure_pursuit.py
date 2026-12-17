"""Pure pursuit path follower.  [STUDENT -- implement]

Algorithm
---------
1. Find the point on the path closest to the robot. Track progress along the
   path so the robot never "jumps back" to an earlier part of a path that
   passes close to itself.
2. Pick the carrot: the point a lookahead distance L further along the path
   (clamp to the path's end).
3. Express the carrot in the robot frame: (x_r, y_r) = to_robot_frame(pose, carrot).
4. Curvature of the arc through the robot and the carrot:
       kappa = 2 * y_r / (x_r^2 + y_r^2)
5. Command: v (your choice of speed policy), w = v * kappa.

Things you will need to handle (and discuss in the report)
-----------------------------------------------------------
* the carrot behind the robot (e.g. at the start) -> rotate in place first?
* tight curves: slow down? (the "regulated pure pursuit" variant does)
* the lookahead distance: fixed, or scaled with speed? Trade-off?
* slowing down as the end of the path approaches.

Stay within the TurtleBot3 limits: |v| <= 0.22 m/s, |w| <= 2.84 rad/s
(TurtleBot.set_cmd_vel clips anyway, but clipping w alone changes your curvature).

Put the carrot in self.debug["carrot"] so the map overlay can draw it.
"""

import math  # noqa: F401

import numpy as np  # noqa: F401

from ..geometry import to_robot_frame  # noqa: F401
from .base import PathFollower


class PurePursuit(PathFollower):
    name = "pure_pursuit"

    def __init__(self, v_desired=0.18, lookahead_time=1.6, lookahead_min=0.25,
                 lookahead_max=0.50, min_turn_radius=0.45, v_min=0.05,
                 approach_dist=0.5, rotate_threshold=math.radians(40),
                 w_rotate=1.2, w_max=1.8, **params):
        # Parameters arrive from config.FOLLOWERS["pure_pursuit"]; rename or
        # drop any you do not use.
        super().__init__(**params)
        self.v_desired = v_desired
        self.lookahead_time = lookahead_time
        self.lookahead_min = lookahead_min
        self.lookahead_max = lookahead_max
        self.min_turn_radius = min_turn_radius
        self.v_min = v_min
        self.approach_dist = approach_dist
        self.rotate_threshold = rotate_threshold
        self.w_rotate = w_rotate
        self.w_max = w_max

    def reset(self):
        """Called by set_path(): reset progress along the new path."""
        # TODO
    
        pass

    def compute(self, pose, scan, dt):
        """Return (v, w) for the current pose (x, y, theta)."""
        print("Pure Pursuit sees ", self.path, " as path")
        
        node_times = [0.0]
        waypoint_list = []
        waypoint_times = [0.0]



        for i in range(len(self.path) - 1): # To compute the time at which we arrive at each node stored in an array "node_times"
            timeatnodes = math.dist(self.path[i], self.path[i+1]) / self.v_desired
            node_times.append(timeatnodes + node_times[i])

            waypoints = np.linspace(self.path[i], self.path[i+1], num = 50)
            waypoint_list.append(waypoints)
            timeatwypts = np.linspace(node_times[i], node_times[i+1], num = 50)
            waypoint_times.append(timeatwypts)

            print("Node", i, " is at ", self.path[i], " at ", node_times[i], " time")

        print("(x,y) is ", pose, "?")
        print(type(waypoint_list))
        print(type(waypoints[0]))
        print(waypoints)
        pose_list = np.asarray(pose)
        print(">>", pose_list)
        wypt_list = np.array(waypoint_list)
        print(">", wypt_list[0,0])

        distances = []
        for j in wypt_list:
            dist = math.dist(wypt_list[0,j],pose[:2])
            distances.append(dist)

        #nearest_wypt_idx = min(math.dist(pose_list[:2], key=lambda p: wypt_list[p]))
        # print("the index is ", nearest_wypt_idx)
        nearest_wypt_idx = np.argmin(distances)
        nearest_wypt_time = waypoint_times[nearest_wypt_idx]

        print("t = ", nearest_wypt_time)

        carrot_time = nearest_wypt_time + self.lookahead_time
        nearest_carrot_idx = np.argmin(waypoint_times, key=lambda p: math.dist(p, carrot_time))
        carrot = waypoint_list[nearest_carrot_idx]

        (x_r, y_r) = to_robot_frame(pose, carrot)
        kappa = 2 * y_r / (x_r^2 + y_r^2)
        w = self.v_desired * kappa

        self.debug["carrot"] = carrot

        return (self.v_desired, w)
