"""RRT and RRT* in continuous (x, y) space.  [STUDENT -- implement plan()]

Requirements
------------
RRT  : grow a tree from the start by repeatedly
         1. sampling a point (with probability goal_bias, sample the goal itself),
         2. finding the nearest tree node,
         3. steering at most `step` metres toward the sample,
         4. adding the new node if the edge is collision-free,
       and stop as soon as a node can be connected to the goal.
RRT* : same tree growth, plus
         * choose-parent: connect the new node to the neighbour (within a radius
           r(n) that shrinks with the number of nodes n) giving the lowest
           cost-from-start,
         * rewire: for each neighbour, re-parent it through the new node if that
           lowers its cost (remember that its descendants' costs change too),
         * keep sampling for the whole iteration budget and return the best path.

Return a PlanResult (planners/base.py):
    PlanStatus.OK            path = [(x, y), ...] from start to goal
    PlanStatus.GOAL_OCCUPIED goal is not collision-free
    PlanStatus.NO_PATH       iteration budget spent without reaching the goal
and include in `info`: "iterations", "nodes", and "tree_edges" (a list of
((x0, y0), (x1, y1)) pairs) so the navigator can draw your tree.

Collision checking (mp2nav/occupancy_grid.py)
---------------------------------------------
    costmap.is_free(x, y, min_clearance=None)
    costmap.segment_free(p, q, min_clearance=None)
    costmap.clearance(x, y)          costmap.bounds -> (xmin, xmax, ymin, ymax)
    costmap.free_area()              (for the RRT* radius formula)

`clearance` below is the extra margin to demand of tree edges. Raw RRT edges
hug obstacles and a path follower cuts corners between waypoints, so checking
edges with only the robot radius tends to end in collisions. If the start or
goal itself has less clearance than that, relax the check for edges that touch it.

Use self.rng (a numpy Generator) for all randomness so runs are repeatable
for a given seed.
"""

import math  # noqa: F401

import numpy as np

from .base import GlobalPlanner, PlanResult, PlanStatus


class RRTPlanner(GlobalPlanner):
    name = "rrt"

    def __init__(self, costmap, step=0.30, goal_bias=0.10, max_iter=6000,
                 clearance=0.18, seed=None, shortcut=False, star=False,
                 rewire_radius_max=1.0, **params):
        super().__init__(costmap, **params)
        self.step = step
        self.goal_bias = goal_bias
        self.max_iter = max_iter
        self.clearance = clearance
        self.shortcut = shortcut            # optional (bonus): line-of-sight path shortcutting
        self.star = star                    # True -> RRT* behaviour
        self.rewire_radius_max = rewire_radius_max
        self.rng = np.random.default_rng(seed)

    def reseed(self, seed):
        """Called by the batch runner before each repeat."""
        self.rng = np.random.default_rng(seed)

    def plan(self, start, goal):
        """start, goal: (x, y) in metres. Returns a PlanResult."""
        # TODO: implement RRT (and RRT* when self.star is True)
        return PlanResult(None, PlanStatus.NOT_IMPLEMENTED, {"iterations": 0})

    """
    id the tree / the space to be plotted on

    create nodes from random points in the Space 

    connect the new node with the old node 

    make sure the node isn't on something/obstacle

    if the new point = goal, success

    if the function creates the max amount of nodes, fail 

    return the path from qstart to qgoal
    """

class RRTStarPlanner(RRTPlanner):
    name = "rrtstar"

    def __init__(self, costmap, max_iter=5000, **params):
        params["star"] = True
        super().__init__(costmap, max_iter=max_iter, **params)
    """
    same as rrt, BUT the second  tree from the goal needs to also be constantly looking for the 
    closest node on the other tree with no collision
    """