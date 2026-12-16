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

    def get_nearest_node(self,node_list,rand_node):
        """Generate a random node in the map."""

    
    def reseed(self, seed):
        """Called by the batch runner before each repeat."""
        self.rng = np.random.default_rng(seed)

   
    def plan(self, start, goal):
        node_list = [start]
        tree_edges = []
        iterations = 0
        nodes = 0
        path = None
        parent = {start: None}
        status = PlanStatus.NO_PATH

        def cost(n):
            c = 0.0
            while n != start:
                c += math.dist(n, parent[n])
                n = parent[n]
            return c
        
        if not self.costmap.is_free(start[0],start[1]):
            return PlanResult(path = None,status = PlanStatus.START_OCCUPIED,info = None)
        
        if not self.costmap.is_free(goal[0],goal[1]):
            return PlanResult(path = None,status = PlanStatus.GOAL_OCCUPIED,info = None)


        
        gamma = 2.2 * math.sqrt(1.5 * self.costmap.free_area() / math.pi)
        
        for i in range(self.max_iter):
            iterations += 1
            rand_node = (self.rng.uniform(self.costmap.bounds[0], self.costmap.bounds[1]), self.rng.uniform(self.costmap.bounds[2], self.costmap.bounds[3]))
            nearest_node = min(node_list, key=lambda p: math.dist(p, rand_node))
            if self.costmap.segment_free(nearest_node, rand_node, min_clearance=self.clearance):
                node_list.append(rand_node)
                tree_edges.append((nearest_node,rand_node))
                nodes += 1

                if self.star:
                    count = len(node_list)
                    radius = min(self.rewire_radius_max,
                                 gamma * math.sqrt(math.log(count) / count))
                    near = [p for p in node_list[:-1]
                            if math.dist(p, rand_node) <= radius]

                    # choose the cheapest collision-free parent
                    parent[rand_node] = nearest_node
                    for p in sorted(near, key=lambda p: cost(p) + math.dist(p, rand_node)):
                        if p == nearest_node or self.costmap.segment_free(p, rand_node, min_clearance=self.clearance):
                            parent[rand_node] = p
                            break

                    # rewire neighbours through the new node if that's cheaper
                    new_cost = cost(rand_node)
                    for p in near:
                        if new_cost + math.dist(rand_node, p) < cost(p) and self.costmap.segment_free(rand_node, p, min_clearance=self.clearance):
                            parent[p] = rand_node

                    continue   # skip the early goal check and break
                
                if self.costmap.segment_free(goal, rand_node, min_clearance=self.clearance):
                    node_list.append(goal)
                    tree_edges.append((rand_node, goal))

                    path = [goal]
                    target_pt = goal
                    while target_pt != start:
                        for edge in tree_edges:
                            if edge[1] == target_pt:
                                path.append(edge[0])
                                target_pt = edge[0]

                    path.reverse()
                    status = PlanStatus.OK
                    break
        
        if self.star:
            for p in sorted(node_list, key=lambda p: cost(p) + math.dist(p, goal)):
                if self.costmap.segment_free(p, goal, min_clearance=self.clearance):
                    parent[goal] = p
                    n = goal
                    path = []
                    while n is not None:
                        path.append(n)
                        n = parent[n]
                    path.reverse()
                    status = PlanStatus.OK
                    break
            tree_edges = [(p, c) for c, p in parent.items() if p is not None]
        
        results = PlanResult(path = path,status = status)
        results.info = {"iterations": iterations, 
                        "nodes": nodes, 
                        "tree_edges": tree_edges}
        return results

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