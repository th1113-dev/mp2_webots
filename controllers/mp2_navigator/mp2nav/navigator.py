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
        # VARIABLES NEEDED
        pose = self.robot.get_pose()
        print("the pose is = ", pose)
        Tpose = self.robot.get_true_pose()  # HEHEHEHEHE
        clearance = self.costmap.clearance(Tpose[0], Tpose[1]) 
        scan = self.robot.get_scan()
        mission_time = self.robot.time
        outcome = self.planners[self.planner_name].plan(pose[:2], self.goal)
        path = outcome.path
        dist2goal = dist(pose, self.goal) 
        tree_edges = outcome.info["tree_edges"]
        carrot = None
        #VARIABLES NEEDED

        # RRT testing stuff - NOTE: CHECK TO DELETE LATER
        self.viz.draw_path(path, self.planner_name)
        self.viz.draw_tree(tree_edges)
        # trail + map overlay, every step

        # NOTE GENERAL - Need to check and see if I can initialize the viz, recorder, and overlay stuff even needs to be initialized with if
        # Idk, it worked first time. Gonna mess around and see what breaks


        #Some basic success/failure stuff below
        #BASIC_SUCCESS/FAILURE - Doing this for organization
        if self.state in TERMINAL:
            self.robot.stop()
            self._draw(self.robot.get_true_pose(), None)
            return self.state
           
        if self.state == IDLE and mission_time == 0.0:
                self.state = PLANNING
                return self.state
        elif self.state == IDLE and mission_time != 0.0:
                self.state = REACTIVE
                return self.state
                

        if self.robot.in_collision(): # Collision checker and reaction ---> (Death)
            if self.p["abort_on_collision"]: # NOTE - check if this is valid 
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
        #BASIC_SUCCESS/FAILURE


        #Planning state stuff below
        #PLANNING ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
        if self.state == PLANNING:
            
            self.robot.stop() # Putting on the thinking cap

            start_plan_timer = time.perf_counter() #
            t_plan =  -(start_plan_timer - mission_time) # NOTE - IF THE PLANNING TIME IS MESSED UP, CHECK THIS
            print(f'planning time>> {t_plan}')

            if self.recorder:
                self.recorder.log_plan(path, t_plan ,self.replans > 0)
        
            if self.viz and self.p["draw_tree"]: # NOTE - I'm starting to think I don't need to initialize this much. Check later.
                if tree_edges:
                    self.viz.draw_tree(tree_edges) 

            if not outcome.ok: # Plan check - Can we do it?
                self.abort("UNREACHABLE", "Plan unsuccessful... **Thinking hat off**")
                self._draw(pose, scan)
                return self.state

            self.path = path
            follow = self.followers[self.follower_name]

            follow.set_path(self.path) # Follow the new path found - WE GOT ONE

            if self.viz: # Shows what's going on with the stuff and how it's following 
                self.viz.draw_path(self.path, self.planner_name)
            if self.overlay:
                self.overlay.set_plan(self.path,tree_edges,self.planner_name)

            self.state = FOLLOWING
            self._say("Plan: SUCCESSFUL - Mode: FOLLOWING - Depression: CURED") # NOTE - Change this later. May be concerning
        #PLANNING ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++


        # Following state stuff
    # FOLLOWING ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
        elif self.state == FOLLOWING:

            print("START DEBUGGING")
            # NOTE - My friend from California called me and I showed him this gross monstrosity - He noted a few things I'm gonna test
            # Sorry if this breaks your tests, Jen 
            print(path) # I was told that I may have this value already and I'm pissed bruh
            print(type(path))
            dev_check= 1000 # NOTE The deviation might be a little off
            # NOTE - ADVICE FROM JEFF - Check out the variables forward and the deviation based on that
            #The values need to be a bit nicer. Need to clean this up a bit so I can at least explain it better

            for i in range(len(path) - 1):
                look_ahead = path[i+1]-path[i] # Looks forward to see the distance between a point and the next
            # Trying to define wander because I had the equation for deviation and stuff wrong from the equation I had
            # I'll fix you soon drift/wander... I promiseS
                if wander < 1e-9: # NOTE Tight, tight fuckin tolerance - edit to be tighter or looser as needed
                    closest = path[i]
                else:
                    correction = np.dot( - path[i], look_ahead) / wander # Need to see if this is correct for the correction
                    # NOTE Future Theo - THis is the inner product of the path, the look ahead distance and the amount of wander/drift.
                    # Check math for correctness. Weird errors were popping up in Jen's test last night and this morning
                    correction = np.clip(correction, 0.0, 1.0) 
                    closest = path[i] + correction*look_ahead #New point ahead of the current

            print("END DEBUGGING - YOU DID IT")
            

            stuck = (t_plan >= self.p["stuck_time_s"])
            lost = (dev_check > self.p["max_deviation"])

            if stuck or lost: # NOTE - edit the deviation. Something seems weirdly off but I have no idea what it is
                if self.replans < self.p["max_replans"]:
                    self.replans += 1
                    self.state = PLANNING
                    self.robot.stop()
                    self._say("Awww, Dang it! - Mode: PLANNING")
                    self._draw(pose, scan)
                    return self.state
                else:              
                    self.abort("STUCK", "I can't do this anymore...")
                    self._draw(pose, scan)
                    return self.state
                
            v, w = follow.compute(pose, scan, self.robot.dt)
            carrot = follow.debug.get("carrot")
        # FOLLOWING ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

        # REACTIVE %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
        elif self.state == REACTIVE: # NOTE So far, nothing I see triggers reactive inside here. Mainly in APF
           
            if dist2goal <= self.p["goal_tolerance"]: # Success check (HORRAY!!!!)
                        if self.recorder: # NOTE The fuck? - tried this and it worked??? FUTURE THEO - CHECK THIS SHIIIII
                            self.recorder.log(mission_time, Tpose, self.robot.cmd, clearance)
                        self.abort("SUCCEEDED", "**CONFETTI** - Robot has reached goal")
                        self._draw(pose, scan)
                        return self.state
            elif stuck == True and dist2goal <= self.p["goal_tolerance"]:
                self.abort("FAILED", "Stuck in local minima")

            self._draw(pose, scan)
            v, w = self.reactive.compute(pose, scan, self.goal)
            v_control = np.clip(v, 0.0,0.22) #Speed can either be none or its max at 0.22m/s
            w_control = np.clip(w,0.0,2.84) #Angular velocity can either be 0 or 2.84 rads/s

            self.robot.set_cmd_vel(v_control,w_control)

            if self.recorder:
                self.recorder.log(mission_time, Tpose, self.robot.cmd, clearance)

        return self.state
        # REACTIVE %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

        

       
        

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
