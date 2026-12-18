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
        h_start = np.linalg.norm(g_point-s_point)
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
           

        dimension = 10
        x = np.linspace(min_x, max_x, dimension)
        y = np.linspace(min_y, max_y, dimension)
        grid_x, grid_y = np.meshgrid(x,y) # hehehe griddy
        Node_grid = np.empty((dimension,dimension), dtype=object) 

        for i in range(dimension):
           for j in range(dimension):
              Node_grid[i,j] = Node((grid_x[i,j], grid_y[i,j]))

        # print(Node_grid)

        def explore_node(self, Node_grid, dimension, point):
           Node_grid[point].explored = True
           x,y = point
           if x < dimension-1:
              coords = Node_grid[x+1,y].coords
              
              
              


        status = PlanStatus.NO_PATH
        path = None # List of tuples
        expanded = 0
        points = self.costmap.bounds
        print(points)
        Nodes_wait =[start] #Put nodes that haven't been seen/evaluated here
        Nodes_eval = [] # putting nodes that have been evaluated here. Start goes here first. I'll figure out how to append later

        for points in points:
           Nodes_wait.append((points))

        def g_val(n): # cost similar to Jen's cost 
           g = 0.0
           while n != start:
              ix, iy = self.costmap.world_to_grid(n)
              g += math.dist(n, parent[n]) + self.costmap.cost[iy,ix]
              # NOTE above, I'm using distance + cost from costmap (Hoping it works despite switched y and x)
              if self.costmap.inbounds[ix, iy] == True:
                  g += math.inf # just for insurance, I'm making it so that the costs of the obstacles and boundaries are too expensive
              n = parent[n]
           return g

        def h_val(n):
           h = math.dist(goal, start)
           while n != start:
              h = math.dist(goal, parent[n])
              n = parent[n]
           return h

        def neighbors(n):
           nearest = []
           for points in points:
            nearest.append(min(math.dist(parent[n], (points[0], points[1]))))
           return nearest


        
        # Using the principles from Robotics, visions and controls. The Euclidean dist is the heuristic - as the crow flies
        # above is the initial heuristic (Start --> goal). i'll adjust later if its cooked, but the book says it's ok :DDDD
        

        # The above is to ensure goal and start are not occupied

        for i in range(self.costmap.width): # may need to change

          f = []
          print(f"this is part 1 to see if the parent changes: {parent}")
          h = h_val(i)
          g = g_val(i)
          neighbors = neighbors(i)
          
          for n in range(len(neighbors)):
             f.append(h + g)

          cheapest = min(f)
          print(f'this is the test of the index of the cheapest: {cheapest}')
          expanded += f[cheapest]
          print(f"this is to test if the expansion works: {expanded}")
          parent = neighbors[cheapest]
          print(f"this is part 2 of the test to see if the parent changed: {parent}")
          path.append(parent)

          if parent == goal:
             status = PlanStatus.OK
          elif parent != goal and i == self.costmap.width:
             status = PlanStatus.NO_PATH

          # NOTE I need to: Access the points and select neighbors, select best neighbor from costs, reiterate until I hit the goal

          

          
          result = PlanResult(path=path, status=status)
          result.info = {'expansions': expanded}

          return result

          


        return PlanResult(None, PlanStatus.NOT_IMPLEMENTED, {"expanded": 0})
