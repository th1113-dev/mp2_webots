"""Global-planner interface.  [PROVIDED]

Every global planner takes a start and goal in world coordinates and returns a
PlanResult. The navigator never needs to know which algorithm it is calling.
"""


class PlanStatus:
    OK = "OK"
    NO_PATH = "NO_PATH"                  # search exhausted / iteration budget spent
    START_OCCUPIED = "START_OCCUPIED"    # robot is inside an obstacle (no nearby free cell)
    GOAL_OCCUPIED = "GOAL_OCCUPIED"      # goal is inside an obstacle or its inflation
    NOT_IMPLEMENTED = "NOT_IMPLEMENTED"


class PlanResult:
    """Output of GlobalPlanner.plan().

    path   : list of (x, y) world points from start to goal, or None on failure
    status : one of PlanStatus
    info   : dict of planner-specific diagnostics, e.g.
             {"expanded": 812}                       for A*
             {"iterations": 1500, "nodes": 900,
              "tree_edges": [((x0, y0), (x1, y1)), ...]}   for RRT / RRT*
             The navigator draws info["tree_edges"] if present.
    """

    def __init__(self, path, status, info=None):
        self.path = path
        self.status = status
        self.info = info or {}

    @property
    def ok(self):
        return self.status == PlanStatus.OK and self.path is not None and len(self.path) >= 2


class GlobalPlanner:
    """Base class. Subclasses implement plan()."""

    name = "base"

    def __init__(self, costmap, **params):
        self.costmap = costmap
        self.params = params

    def plan(self, start, goal):
        """start, goal: (x, y) in metres. Returns a PlanResult."""
        xs, ys = start
        xg, yg = goal
        
        #NOTE (For future Theo and Jen... in like 2 hours): The plan function here needs fixing bad. Need to verify how to implement it into astar and rrt
        #this may not even be correct below as it references plan status. I'm gonna check again once I hit some errors


        if [xs,ys] == obs:
            return PlanStatus.START_OCCUPIED
        elif [xg, yg] == obs:    
            return PlanStatus.GOAL_OCCUPIED
        
        for i in range(len(path)):
            if path[i] == obs[i]: #Needs hella fixing
                return PlanStatus.NO_PATH

            return PlanStatus.OK
          
        raise NotImplementedError
