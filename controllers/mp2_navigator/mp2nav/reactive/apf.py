"""Artificial potential field (APF) reactive planner.  [STUDENT -- implement]

Uses only the current pose, the goal and the laser scan -- no map.

Required pieces (handout, Code Deliverable 1)
---------------------------------------------
* attractive potential toward the goal (quadratic near the goal, conic far
  away is the usual choice -- the conic part keeps the force bounded),
* repulsive potential away from obstacles within an influence distance Q*,
  computed from the laser scan,
* the gradient (force) of the total field, and
* velocity commands (v, w) for a differential-drive robot derived from it.

Laser scan API (mp2nav/robot_interface.py, class LaserScan)
------------ https://github.com/th1113-dev/mp2_webots------------------------------------------------
    scan.ranges, scan.angles, scan.valid
    scan.points_base()          valid returns in the robot frame, (M, 2)
    scan.points_world(pose)     valid returns in the world frame, (M, 2)

Design questions to answer in your report: how do you turn hundreds of laser
returns into repulsive forces without a long wall swamping a small pillar?
How do you map a force vector to (v, w) for a robot that cannot move sideways?
What happens in the U-trap, and why?
"""

import math  # noqa: F401

import numpy as np  # noqa: F401

from ..geometry import wrap_angle  # noqa: F401


class APFPlanner:
    name = "apf"

    def __init__(self, zeta=1.0, d_star=1.0, eta=0.002, q_star=0.50,
                 robot_radius=0.105, v_max=0.18, w_max=1.8, **extra):
        # Parameter names follow Choset et al.: zeta (attractive gain), d_star
        # (quadratic-to-conic switch distance), eta (repulsive gain), q_star
        # (obstacle influence distance). They come from config.APF; add your
        # own there and they arrive in `extra`.
        self.zeta = zeta
        self.d_star = d_star
        self.eta = eta
        self.q_star = q_star
        self.robot_radius = robot_radius
        self.v_max = v_max
        self.w_max = w_max
        self.extra = extra

    def attractive_force(self, q, goal):
        """Negative gradient of U_att at position q (numpy array (2,))."""
        # TODO
        compare = np.linalg.norm(q - goal)
        
        if q <= self.d_star:
            Force = -self.zeta * (q - goal) 
            return Force
        elif q > self.d_star:
            Force = -self.zeta * self.d_star * ((q - goal)/compare)
            return Force

        # the above may need to be edited to index and return a set of coords or forces in the y and x. I'll have to see

        return np.zeros(2), print("No force applied from any source")

    def repulsive_force(self, q, obstacle_points):
        """Negative gradient of U_rep at q from world-frame obstacle points (M, 2)."""
        # TODO
        rho_0 = self.q_star
        rho_Oq = np.linalg.norm( q - obstacle_points)
        if rho_Oq <= rho_0:
            Force = self.eta * ((1/rho_Oq) - (1/rho_0))*((1/rho_Oq)**2)*((q-obstacle_points)/(np.linalg.norm(q - obstacle_points)))
            return Force

        # Again, May have to be a set of coords or a pair of forces in the x and y
        return np.zeros(2)

    def compute(self, pose, scan, goal):
        """Return (v, w) for pose (x, y, theta), a LaserScan and goal (x, y)."""
        # TODO: combine the forces and convert them to a unicycle command
        # NOTE: me and Jen will do this one together. ALSO - ADD STUFF FROM GEOMETRY!!! IT LOOKS SUPER IMPORTANT (Probably just wrap angle)
        return 0.0, 0.0
