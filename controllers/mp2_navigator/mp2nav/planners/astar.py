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

from .base import GlobalPlanner, PlanResult, PlanStatus
from


class AStarPlanner(GlobalPlanner):
    name = "astar"

    def __init__(self, costmap, cost_weight=3.0, simplify=True, **params):
        super().__init__(costmap, **params)
        self.cost_weight = cost_weight      # weight of the inflation-cost penalty
        self.simplify = simplify            # optionally drop collinear points from the result

    def plan(self, start, goal):
        """start, goal: (x, y) in metres. Returns a PlanResult."""
        # TODO: implement A*
        # I'm trying :'(

        """
        Pulling inspo from the following: 

        https://www.datacamp.com/tutorial/a-star-algorithm - initial setup guidance from here
        https://stackoverflow.com/questions/53513/how-do-i-check-if-a-list-is-empty - Check if lists are empty



        """


        verdict = GlobalPlanner.plan(self, start, goal)
        xs, ys = start
        xg, yg = goal

        Nodes_wait = [start] # putting nodes that have been evaluated here. Start goes here first. I'll figure out how to append later

        Nodes_eval =[] #Put nodes that haven't been seen/evaluated here

        chosen_p = [start] # list of nodes the robot will travel to. May be unnecessary here

        h_start = math.sqrt((xg - xs)**2 + (yg - ys)**2) # Using the principles from Robotics, visions and controls. The Euclidean dist is the heuristic - as the crow flies
        # above is the initial heuristic (Start --> goal). i'll adjust later if its cooked, but the book says it's ok :DDDD

        g_start = 0 # initial cost from start. I need to figure out how to implement costs in the future

        f_start = g_start + h_start # initial cost from the start point. Gods help me I hope this is correct




        if verdict == "GOAL_OCCUPIED":
          return print("Failure - Code.GO")
        elif verdict == "START_OCCUPIED":
          return print("Failure - Code.SO")
        elif verdict == "NO_PATH":
          return print("Failure - Code.NP")

        while verdict == "OK": #this may make an infinite loop. I think I can get away with deleting this in a bit after the first test
           while Nodes_wait: # trying to see if I can do this 
              cheapest = min(Nodes_wait) # need to edit this to choose the one with the lowest f-val
              xc,yc = cheapest
              g_cheapest = 2 # Yeah this is a BS value. Need to see how to efficiently find cost
              h_cheapest = math.sqrt((xg - xc)**2 + (yg - yc)**2)


              if cheapest == goal:
                chosen_p.append(goal)
                return chosen_p
              
              Nodes_eval.append(Nodes_wait.pop(cheapest)) # Seeing if I can put the new cheapest nodes into the evaluated pile


              for neighbor in Nodes_eval: # may need to switch this to Nodes_wait
                 if neighbor in Nodes_wait:
                    continue

                 g_next = g_cheapest + h_cheapest #NOTE Future theo, look here!
              
           return print("yo mama")
        
            
           


      



        return PlanResult(None, PlanStatus.NOT_IMPLEMENTED, {"expanded": 0})
