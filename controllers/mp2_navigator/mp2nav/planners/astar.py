"""A* on the inflated costmap.  [STUDENT -- implement plan()]

Requirements
------------
* Search the costmap grid (self.costmap) from the start cell to the goal cell
  with an 8-connected neighbourhood.
* Never expand a lethal cell (costmap.lethal[iy, ix] is True). Do not let a
  diagonal move cut the corner of a lethal cell.
* Use an admissible heuristic (e.g. octile distance in metres).
* Edge cost: at least the step length. You may add a penalty from
  costmap.cost[iy, ix] (0..1, high near obstacles) so paths keep away from
  walls. Explain your choice in the report.
* Return a PlanResult (see planners/base.py):
    - PlanStatus.OK with a list of world (x, y) points from start to goal
    - PlanStatus.GOAL_OCCUPIED if the goal cell is lethal or outside the map
    - PlanStatus.START_OCCUPIED if no free cell is near the start
    - PlanStatus.NO_PATH when the open list empties (goal unreachable)
  and put diagnostics such as the number of expanded nodes in `info`.

Useful costmap API (mp2nav/occupancy_grid.py)
---------------------------------------------
    costmap.world_to_grid(x, y) -> (ix, iy)      costmap.grid_to_world(ix, iy) -> (x, y)
    costmap.in_bounds(ix, iy)                    costmap.lethal[iy, ix], costmap.cost[iy, ix]
    costmap.nearest_free_cell(ix, iy)            costmap.width, costmap.height, costmap.resolution

Hints: `heapq` gives you a priority queue; store (f, tie_breaker, cell).
Check a popped cell against a closed set -- the heap will hold stale entries.
"""

import heapq  # noqa: F401
import math  # noqa: F401
import numpy as np

from .base import GlobalPlanner, PlanResult, PlanStatus

      
class AStarPlanner(GlobalPlanner):
    name = "astar"

    def __init__(self, costmap, cost_weight=3.0, simplify=True, **params):
        super().__init__(costmap, **params)
        self.cost_weight = cost_weight      # weight of the inflation-cost penalty
        self.simplify = simplify            # optionally drop collinear points from the result

    #def Nodes(coords) # may need to make a function that MAKES nodes. Holy crud

    def plan(self, start, goal):
        """start, goal: (x, y) in metres. Returns a PlanResult."""
        # TODO: implement A*
        # I'm trying :'(

        """
        Pulling inspo from the following: 

        https://www.datacamp.com/tutorial/a-star-algorithm - initial setup guidance from here
        https://stackoverflow.com/questions/53513/how-do-i-check-if-a-list-is-empty - Check if lists are empty



        """

        if not self.costmap.is_free(start[0],start[1]):
            return PlanResult(path = None,status = PlanStatus.START_OCCUPIED,info = None)
                
        if not self.costmap.is_free(goal[0],goal[1]):
            return PlanResult(path = None,status = PlanStatus.GOAL_OCCUPIED,info = None)

        g_point = self.costmap.world_to_grid(goal[0],goal[1])
        s_point = self.costmap.world_to_grid(start[0],start[1])

        map = self.costmap.resolution
        print(map)

        neighbor_pts = [(0,1,1), (1,0,1), (0,-1,1), (-1,0,1),(-1,1,math.sqrt(2)),(1,1,math.sqrt(2)),(1,-1,math.sqrt(2)),(-1,-1,math.sqrt(2))]
        # Starting at the og, all 8 surrounding neighbors and the distance cost between the start and them
        
        Nodes_eval =[]
        decisive = 0 # Trying an iterable value that will help with deciding btwn two nodes of equal cost
        h_start = np.linalg.norm(np.subtract(g_point,s_point))
        heapq.heappush(Nodes_eval, (h_start,decisive,s_point))

        parents ={}
        g_nodes = {s_point: 0.0}
        expand = 0 # How much we expanded
        explored = set() #Any nodes that are explored

        while Nodes_eval:
           _,_,p_evaluating = heapq.heappop(Nodes_eval)
           if p_evaluating in explored:
              continue # NOTE If note is explored, move on
          
           explored.add(p_evaluating) #Make note that the node was explored
           expand += 1 #We've moved one step

           if p_evaluating == g_point:
              path = [p_evaluating]
              while path[-1] in parents:
                 path.append(parents[path[-1]]) # shove all of the points from now to the beginning into a list
              print(f"this is the path before: {path}")
              path.reverse() # Reverse for correct order
              print(f"this is the path after: {path}")
              golden_path = [self.costmap.grid_to_world(i,j) for i, j, in path] # Please please please get the reference
              golden_path[0] = start
              golden_path[-1] = goal
              #if self.simplify:
                #golden_path = self.simplify(golden_path)
              result = PlanResult(path=golden_path, status=PlanStatus.OK)
              result.info = {"expanded": expand}
              return result

           x_eval,y_eval = p_evaluating
           for i, j, dist in neighbor_pts:
              x_next, y_next = x_eval +i, y_eval+j
              if not self.costmap.in_bounds(x_next,y_next):
                 continue # Skip points that are not inbounds
              if self.costmap.lethal[y_next,x_next]:
                 continue # And frickin dodge and jump away from lethal pts

              next_pt = (x_next,y_next)
              if next_pt in explored:
                 continue #Check to see if a point next to us is already visited

              cost = map * dist
              tax = self.costmap.cost[y_next,x_next]
              edge_tax = cost * (1.0 + self.cost_weight*tax) # Added tax should be none if not an edge
              g_next = g_nodes[p_evaluating] + edge_tax

              if g_next < g_nodes.get(next_pt, math.inf):
                 parents[next_pt] = p_evaluating
                 g_nodes[next_pt] = g_next
                 f = g_next + np.linalg.norm(np.subtract(g_point,next_pt))
                 decisive +=1
                 heapq.heappush(Nodes_eval, (f,decisive,next_pt))

        result = PlanResult(path=None, status=PlanStatus.NO_PATH)
        result.info={"expanded": expand}
        return result

        return PlanResult(None, PlanStatus.NOT_IMPLEMENTED, {"expanded": 0})