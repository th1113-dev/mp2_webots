"""Navigator: the supervisory layer of the planning hierarchy.  [STUDENT -- complete tick()]

Responsibilities (from the handout):
  * receive the latest robot pose and the goal pose
  * call and manage the selected planner (global planner + local controller,
    or the reactive APF planner on its own)
  * send waypoints / velocity commands to the controller
  * log performance metrics

State machine
-------------

            set_goal()
    IDLE ---------------> PLANNING --(plan ok)--> FOLLOWING --(goal reached)--> SUCCEEDED
                            |   ^                    |
            (no path) ------+   +----(replan)--------+  (off path / no progress)
                |                                    |
                v                                    v
             FAILED  <---------------- (stuck, timeout, collision)

    planner == "apf":  IDLE --> REACTIVE --(goal reached)--> SUCCEEDED
                                  |--(stuck, timeout, collision)--> FAILED

Outcome codes written to the results CSV:
  SUCCEEDED    within goal_tolerance of the goal
  UNREACHABLE  the global planner reported no path (or goal/start occupied)
  STUCK        no progress for stuck_time seconds and no recovery left
  TIMEOUT      mission took longer than its time budget
  COLLISION    the robot touched an obstacle (if abort_on_collision)
"""

import math  # noqa: F401
import time  # noqa: F401

import numpy as np  # noqa: F401

from .geometry import dist

IDLE, PLANNING, FOLLOWING, REACTIVE, SUCCEEDED, FAILED = (
    "IDLE", "PLANNING", "FOLLOWING", "REACTIVE", "SUCCEEDED", "FAILED")
TERMINAL = (IDLE, SUCCEEDED, FAILED)


class Navigator:
    def __init__(self, robot, costmap, planners, followers, reactive, params,
                 recorder=None, viz=None, overlay=None):
        self.robot = robot
        self.costmap = costmap
        self.planners = planners          # {"astar": AStarPlanner, "rrt": ..., "rrtstar": ...}
        self.followers = followers        # {"pure_pursuit": PurePursuit, "pid": ..., "apf": ...}
        self.reactive = reactive          # APFPlanner
        self.p = params
        self.recorder = recorder
        self.viz = viz
        self.overlay = overlay
        self.state = IDLE
        self.goal = None
        self.result = None
        self.status_text = ""
        self.trail = []
        self._step = 0

    # ===================================================================
    # mission bookkeeping  [PROVIDED in the starter code]
    # ===================================================================
    def set_goal(self, goal, planner="astar", follower="pure_pursuit", trial_meta=None):
        """Start a new navigation mission toward goal = (x, y)."""
        if self.state not in TERMINAL:
            self.abort("CANCELLED", "new goal received")
        self.goal = (float(goal[0]), float(goal[1]))
        self.planner_name = planner
        self.follower_name = follower if planner != "apf" else "-"
        self.t_start = self.robot.time
        self.start_pose = self.robot.get_true_pose()
        self.result = None
        self.path = None
        self.replans = 0
        self.collisions = 0
        straight = dist(self.start_pose, self.goal)
        self.timeout = self.p["timeout_base_s"] + self.p["timeout_per_m_s"] * straight
        self.trail = [self.start_pose[:2]]
        self.where_was_i = None # NOTE Trying to see if I can get it to remember the last position it was at
        self.what_time_is_it = None # ADVENTURE TIME - NOTE Also trying to show it when it got lost 
        if self.viz:
            self.viz.clear_plan()
            self.viz.reset_trail()
        if self.overlay:
            self.overlay.set_plan(None)
        if self.recorder:
            meta = dict(trial="interactive", expect="reach", repeat=0, seed=None)
            meta.update(trial_meta or {})
            self.recorder.start(self.t_start, self.start_pose, self.goal, planner,
                                self.follower_name, **meta)
        self.state = REACTIVE if planner == "apf" else PLANNING
        self._say("goal (%.2f, %.2f) with %s%s" % (self.goal[0], self.goal[1], planner,
                  "" if planner == "apf" else " + " + follower))

    def abort(self, status, reason=""):
        """Stop the robot and close the mission with an outcome code."""
        self.robot.stop()
        self.state = SUCCEEDED if status == "SUCCEEDED" else FAILED
        if self.recorder and self.recorder.active:
            self.result = self.recorder.finish(status, reason)
        else:
            self.result = {"status": status, "reason": reason}
        self._say("%s %s" % (status, ("(" + reason + ")") if reason else ""))

    @property
    def done(self):
        return self.state in TERMINAL

    def _say(self, msg):
        self.status_text = msg
        print("[navigator %7.2fs] %s" % (self.robot.time, msg), flush=True)

    # ===================================================================
    # state machine  [STUDENT]
    # ===================================================================
    def tick(self):
        """Run one control step. Called once per simulation step.

        Implement the state machine in the module docstring. Each call:
          * terminal states (IDLE / SUCCEEDED / FAILED): stop the robot
          * PLANNING : call self.planners[self.planner_name].plan(pose[:2], self.goal);
                       on failure -> self.abort("UNREACHABLE", result.status);
                       on success -> give the path to
                       self.followers[self.follower_name].set_path(path) and go to FOLLOWING
          * FOLLOWING: v, w from the follower; REACTIVE: v, w from self.reactive.compute()
          * both: check goal reached (self.p["goal_tolerance"]), collision
            (self.robot.in_collision()), timeout (self.timeout), lack of progress
            (self.p["stuck_time_s"], self.p["progress_epsilon"]) and, when
            following, deviation from the path (self.p["max_deviation"]) ->
            replan up to self.p["max_replans"] times
          * send the command with self.robot.set_cmd_vel(v, w)

        Metrics logging -- call these so the batch runner can score your trials:
            self.recorder.log_plan(path_or_None, planning_time_s, is_replan)   after each plan
            self.recorder.log(t, true_pose, self.robot.cmd, clearance)          each FOLLOWING/REACTIVE step
              (true_pose = self.robot.get_true_pose(),
               clearance = self.costmap.clearance(true_pose[0], true_pose[1]))
        Finish every mission with self.abort(status, reason); status is one of
        SUCCEEDED, UNREACHABLE, STUCK, TIMEOUT, COLLISION.

        Visualisation (optional but needed for a good video):
            self.viz.draw_path(path, self.planner_name)
            self.viz.draw_tree(result.info["tree_edges"])
            self.overlay.set_plan(path, tree_edges, self.planner_name)
            self._draw(pose, scan, carrot)        # trail + map overlay, every step
        """
        if self.state in TERMINAL:
            self.robot.stop()
            self._draw(self.robot.get_true_pose(), None)
            return self.state

        # IDLE $$$$$$$$$$$$$$$$$$$$$$$
        if self.state == IDLE:
            self.robot.stop()
            return self.state
        # IDLE $$$$$$$$$$$$$$$$$$$$$$$


        # VARIABLES NEEDED
        pose = self.robot.get_pose()
        # print("the pose is = ", pose)
        Tpose = self.robot.get_true_pose()  # HEHEHEHEHE
        clearance = self.costmap.clearance(Tpose[0], Tpose[1]) 
        scan = self.robot.get_scan()
        mission_time = self.robot.time
        dist2goal = dist(pose[:2], self.goal) 
        #VARIABLES NEEDED

        #Some basic success/failure stuff below
        #BASIC_SUCCESS/FAILURE/SETUP - Doing this for organization

        if self.robot.in_collision() and self.p["abort_on_collision"]: # NOTE - check if this is valid 
                self.abort("COLLISION", "**BONK** - Robot crashed")
                self._draw(pose, scan)
                return self.state
    
        if dist2goal <= self.p["goal_tolerance"]: # Success check (HORRAY!!!!)
            if self.recorder: # NOTE The fuck? - tried this and it worked??? FUTURE THEO - CHECK THIS SHIIIII
                self.recorder.log(mission_time, Tpose, self.robot.cmd, clearance)
            self.abort("SUCCEEDED", "**CONFETTI** - Robot has reached goal")
            self._draw(pose, scan)
            return self.state

        if mission_time - self.t_start >= self.timeout: # Timer for the mission (In the case of one of the things taking too long)
            self.abort("TIMEOUT", "**BEEP BEEP BEEP** - Your time is up, boy.")
            self._draw(pose, scan)
            return self.state
        #BASIC_SUCCESS/FAILURE/SETUP


        #Planning state stuff below
        #PLANNING ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
        if self.state == PLANNING:
            
            self.robot.stop() # Putting on the thinking cap
            plan = self.planners[self.planner_name]
            t_start = time.perf_counter()
            outcome = plan.plan(pose[:2], self.goal)
            t_plan = time.perf_counter()-t_start
            path = outcome.path
            tree_edges = (outcome.info or {}).get("tree_edges",[])

            if self.recorder:
                self.recorder.log_plan(path, t_plan ,self.replans > 0)

            if not outcome.ok: # Plan check - Can we do it?
                self.abort("UNREACHABLE", outcome.status)
                self._draw(pose, scan)
                return self.state

            self.path = path
            self.followers[self.follower_name].set_path(path)


            if self.viz and self.p["draw_3d"]: # Shows what's going on with the stuff and how it's following 
                self.viz.draw_path(self.path, self.planner_name)
                if self.viz and self.p["draw_tree"]: # NOTE - I'm starting to think I don't need to initialize this much. Check later.
                    self.viz.draw_tree(tree_edges) 

            if self.overlay:
                self.overlay.set_plan(self.path,tree_edges,self.planner_name)

            self.state = FOLLOWING
            self._say("Plan: SUCCESSFUL - Mode: FOLLOWING - Depression: CURED") # NOTE - Change this later. May be concerning
            self._draw(pose,scan)
            return self.state
        #PLANNING ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++


        # Following state stuff
    # FOLLOWING ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        if self.state == FOLLOWING:
            # print("DEBUGGING - START")
            pt = self.path # full array of points in the path
            pt_next = self.path[1:]
            # print(type(pt))
            current_p = pose[:2] # The current position of the robot
            test_min_dev = float(math.inf)
            for a, b in zip(pt, pt_next): 
                # print(f"test a > {a}")
                # print(type(a))
                # print(f"test b > {b}")
                # print(type(b))
                dist2next =  np.subtract(b,a) # Distance to the next pt on the path from the one before
                # print(f"dist2next test > {dist2next}")
                sq_len = float(np.dot(dist2next, dist2next))
                # print(f"sq_len test > {sq_len}")
                if sq_len == 0.0: 
                    deviation = float(np.linalg.norm(np.subtract(current_p, a)))
                else:
                    t = float(np.clip(np.dot(np.subtract(current_p, a),dist2next) / sq_len, 0.0, 1.0))
                    deviation = float(np.linalg.norm(np.subtract(current_p, (np.add(a, t * dist2next)))))
                if deviation < test_min_dev:
                    test_min_dev = deviation
                if test_min_dev > self.p["max_deviation"]:
                     if self.replans < self.p["max_replans"]:
                        self.replans += 1
                        self.state = PLANNING
                        self.robot.stop()
                        self._say("Awww, Dang it! - Mode: PLANNING")
                        self._draw(pose, scan)
                        return self.state
                     self.abort("STUCK", "Replans exhausted... and me too")
                     return self.state
            # print("END DEBUGGING - YOU DID IT")
            

        if self.state == FOLLOWING:
            named_follower = self.followers[self.follower_name] #Get the following alg
            v, w = named_follower.compute(pose, scan, self.robot.dt) # Have the following alg compute the velocity and angle
            carrot = named_follower.debug.get("carrot")
        # FOLLOWING ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

        # REACTIVE %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
        elif self.state == REACTIVE:
            v,w = self.reactive.compute(pose, scan, self.robot.dt)
        # REACTIVE %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

        else:
            self.robot.stop()
            return self.state

        # TRUE STUCK FOR ALL &&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&
        if self.state in (FOLLOWING, REACTIVE):
            current = np.asarray(pose[:2], dtype=float)
            if not hasattr(self, "where_was_i") or self.where_was_i is None:
                self.where_was_i = current
                self.what_time_is_it = mission_time
            elif float(np.linalg.norm(current - self.where_was_i)) >= self.p["progress_epsilon"]:
                self.where_was_i = current
                self.what_time_is_it = mission_time
            elif (mission_time - self.what_time_is_it >= self.p["stuck_time_s"]):
                if self.state == FOLLOWING and self.replans < self.p["max_replans"]:
                    self.replans += 1
                    self.state = PLANNING
                    self.robot.stop()
                    self._say("Mode: PLANNING - I got stuck")
                    self._draw(pose, scan)
                    return self.state
                self.abort("STUCK", "I'm tired of this grandpa")
                self._draw(pose, scan)
                return self.state
        # TRUE STUCK FOR ALL &&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&


        self.robot.set_cmd_vel(float(v), float(w))

        if self.recorder:
            self.recorder.log(mission_time, Tpose, self.robot.cmd, clearance)
        self._draw(pose, scan, carrot)
        return self.state
        

    # -------------------------------------------------------------------
    def _draw(self, pose, scan, carrot=None):
        self._step += 1
        if self.viz and self.p["draw_3d"] and self._step % 6 == 0:
            true = self.robot.get_true_pose()
            self.viz.add_trail_point(true[0], true[1])
        if self._step % 3 == 0:
            true = self.robot.get_true_pose()
            if not self.trail or dist(self.trail[-1], true) > 0.03:
                self.trail.append(true[:2])
        if self.overlay and self._step % self.p["overlay_every"] == 0:
            text = "%s | %s\n%s" % (getattr(self, "planner_name", "-"), self.state, self.status_text[:40])
            self.overlay.update(pose, self.goal, self.trail,
                                scan.points_world(pose) if scan is not None else None,
                                carrot, text)
