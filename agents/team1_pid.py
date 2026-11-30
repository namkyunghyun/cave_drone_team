"""Step 2: fly a recorded route with a PID position loop.

    python -m agents.waypoints runs/manual_....jsonl --out agents/team1_pid_route.json
    python -m cavesim.run --agent agents.team1_pid --map rescue_easy --drones 1 --lidar lite

Phases
  out     follow the recorded route (runs/route.json) toward the survivor
  rescue  near route["survivor_waypoint"], leave the route and fly at the survivor itself
  back    fly home along our OWN breadcrumbs from this flight, reversed. Same flight = same odometry
          drift, so they line up with the rock far better than the recorded return leg does
          (the recording was made on another seed, with a different drift).
  home    once GPS is back outside the cave, fly to the base on GPS and land

The PID turns the position error into a velocity command; LiDAR adds a push away from close rock,
and a stuck detector backs off and retries before skipping a waypoint.
Every tick goes to runs/pid_log.csv to plot and tune.
"""
import csv
import json
from pathlib import Path

import numpy as np

from cavesim.api import Agent, Command, body_to_odom

ROUTE = Path(__file__).with_name("team1_pid_route.json")   # copy of runs/route.json from agents.waypoints
LOG = Path("runs/pid_log.csv")
ACCEPT_R = 1.5        # m: this close to a waypoint, go on to the next (1.0 got stuck 1.1 m short of a wall)
YAW_RATE_MAX = 0.8    # rad/s
KP, KI, KD = 0.8, 0.0, 0.0   # start with P only; add KD if it wobbles, KI if it drifts

# Stuck: odometry drift can put a recorded waypoint slightly inside the rock.
STUCK_TIME = 3.0      # s without getting STUCK_GAIN closer = stuck
STUCK_GAIN = 0.3      # m
ESCAPE_TIME = 1.5     # s: when stuck, back off toward where we came from for this long...
ESCAPE_SPEED = 0.8    # m/s
MAX_ESCAPES = 2       # ...and retry; after this many tries on one waypoint, skip it

# Wall avoidance from LiDAR
WALL_R = 1.0          # m: rock closer than this pushes the drone away
WALL_PUSH = 1.2       # m/s: push speed when touching the rock
V_NEAR, V_FAR = 0.6, 2.0   # m/s: speed limit next to rock / with plenty of space

# Rescue: the rule needs the drone within 3 m of the survivor with a clear line; the recorded route
# only grazed that zone at its dead-end tip, so near it we fly at the survivor itself.
RESCUE_START = 3      # start the approach this many waypoints before route["survivor_waypoint"]
RESCUE_Z = 1.0        # m: aim this far above the survivor
RESCUE_R = 1.0        # m: this close to the aim point = done
RESCUE_STUCK = 6.0    # s without progress during the approach = give up and go home

# Return
CRUMB_STEP = 1.5      # m between breadcrumbs dropped on the way out
GPS_HOLD = 1.0        # s of steady GPS before trusting it (it flickers at the cave mouth)
HOME_ALT = 1.5        # m above the ground on the final GPS leg
HOME_R = 1.0          # m (horizontal, by GPS) from the base = land (the rule allows 3 m)
HOME_STUCK = 8.0      # s without progress on the GPS leg = land where we are


class PID:
    """Three-axis PID on the position error; returns a velocity command, m/s."""

    def __init__(self, kp, ki, kd, i_limit=2.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i_limit = i_limit          # m*s: cap on the integral, so it cannot wind up while blocked
        self.reset()

    def reset(self):
        self.integral = np.zeros(3)
        self.prev_error = None

    def update(self, error, dt):
        p = self.kp * error                                   # P: 멀면 빠르게
        self.integral = np.clip(self.integral + error * dt,
                                -self.i_limit, self.i_limit)
        i = self.ki * self.integral                           # I: 계속 한쪽으로 밀리면 보정
        d = np.zeros(3)
        if self.prev_error is not None and dt > 0:
            d = self.kd * (error - self.prev_error) / dt      # D: 흔들림 줄이기
        self.prev_error = error
        return p + i + d


class PIDFollower(Agent):
    def __init__(self, drone_id, n_drones, info):
        super().__init__(drone_id, n_drones, info)
        route = json.loads(ROUTE.read_text())
        self.sw = route.get("survivor_waypoint")
        wps = np.array(route["waypoints"], dtype=float)
        # Without a survivor mark, fly the whole recording as before; with one, only the way out.
        self.wps = wps if self.sw is None else wps[: min(len(wps), self.sw + 30)]
        self.phase = "out"
        self.i = 0
        self.pid = PID(KP, KI, KD)
        self.vmax = np.array([info["max_speed_xy"], info["max_speed_xy"], info["max_speed_z"]])
        self.base = np.array(info["base"], dtype=float)
        self.target = np.array(info["target"], dtype=float)   # survivor, odom frame
        self.crumbs = []
        self.gps_off = None       # smoothed (GPS - odometry): corrects the drift outside
        self.gps_since = None     # time GPS came back (steady)
        self.last_t = None
        self.skips = 0
        self.escape_until = -1.0
        self.goal = self.wps[0]
        self._new_target(0.0)
        LOG.parent.mkdir(parents=True, exist_ok=True)
        self.log = csv.writer(LOG.open("w", newline=""))
        self.log.writerow(["t", "phase", "wp", "ex", "ey", "ez", "vx", "vy", "vz", "wall_m", "skips"])

    # ------------------------------------------------------------------ helpers
    def _new_target(self, t):
        self.best_d = np.inf      # closest we have been to the current goal
        self.best_t = t           # when best_d last improved by STUCK_GAIN
        self.escapes = 0

    def _advance(self, t, to=None):
        self.i = self.i + 1 if to is None else to
        self.pid.reset()
        self._new_target(t)

    def _stuck(self, d, t, limit):
        """True when the distance d to the current goal has not shrunk by STUCK_GAIN for `limit` s."""
        if d < self.best_d - STUCK_GAIN:
            self.best_d, self.best_t = d, t
            return False
        return t - self.best_t > limit

    def _sense(self, obs):
        """Survivor fix from the detector, breadcrumbs, and the GPS correction."""
        for det in obs.detections:
            # The detector's fix is measured from the current pose, so it carries the same drift as
            # obs.pos and beats the given coordinates. (Idea from agents/planner.py, vDEMO.)
            if det.type == "survivor":
                self.target = body_to_odom(obs, np.asarray(det.rel_pos)[None])[0]
        if self.phase in ("out", "rescue"):
            if not self.crumbs or np.linalg.norm(obs.pos - self.crumbs[-1]) >= CRUMB_STEP:
                self.crumbs.append(obs.pos.copy())
        if obs.gps is None:
            self.gps_since = None
        else:
            off = np.asarray(obs.gps, dtype=float) - obs.pos
            self.gps_off = off if self.gps_off is None else 0.9 * self.gps_off + 0.1 * off
            if self.gps_since is None:
                self.gps_since = obs.t

    def _wall(self, obs):
        """Push-away velocity (3,), its unit direction, and the distance to the nearest rock."""
        if obs.lidar is None or len(obs.lidar) == 0:
            return np.zeros(3), np.zeros(3), np.inf
        rel = body_to_odom(obs, obs.lidar) - obs.pos          # drone -> hit point, odom frame
        d = np.linalg.norm(rel, axis=1)
        ok = d > 0.3
        dmin = float(d[ok].min()) if np.any(ok) else np.inf
        near = ok & (d < WALL_R)
        if not np.any(near):
            return np.zeros(3), np.zeros(3), dmin
        w = (WALL_R - d[near]) / WALL_R                      # 0 at WALL_R, 1 touching
        push = -(rel[near] / d[near, None] * w[:, None]).sum(0)
        push[2] *= 0.5                                       # floor dust makes fake points: go easy on z
        n = np.linalg.norm(push)
        if n < 1e-6:
            return np.zeros(3), np.zeros(3), dmin
        u = push / n
        return u * WALL_PUSH * w.max(), u, dmin

    # ------------------------------------------------------------------ goals per phase
    def _route_goal(self, obs):
        """Waypoint following with stuck handling. Returns the goal, or None when the route ended."""
        last = len(self.wps) - 1
        while True:                       # move on when close enough, or the next one is closer
            d = np.linalg.norm(self.wps[self.i] - obs.pos)
            if d < ACCEPT_R and self.i == last:
                return None
            if self.i < last and (d < ACCEPT_R or np.linalg.norm(self.wps[self.i + 1] - obs.pos) < d):
                self._advance(obs.t)
                continue
            break
        if self._stuck(d, obs.t, STUCK_TIME):
            if self.escapes < MAX_ESCAPES:            # back off, then try the same waypoint again
                self.escapes += 1
                self.escape_until = obs.t + ESCAPE_TIME
                self.best_d, self.best_t = np.inf, obs.t + ESCAPE_TIME
            elif self.i == last:
                return None
            else:                                     # tried enough: skip this one
                self.skips += 1
                self._advance(obs.t)
        return self.wps[self.i]

    def _start_back(self, t):
        crumbs = np.array(self.crumbs[::-1])
        self.wps = crumbs if len(crumbs) else self.base[None] + [0, 0, HOME_ALT]
        self.phase = "back"
        self._advance(t, to=0)

    # ------------------------------------------------------------------ main loop
    def step(self, obs):
        if obs.landed:
            return Command()
        dt = 0.1 if self.last_t is None else obs.t - self.last_t
        self.last_t = obs.t
        self._sense(obs)
        pos = obs.pos

        if self.phase == "out":
            goal = self._route_goal(obs)
            if self.sw is not None and self.i >= max(0, self.sw - RESCUE_START):
                self.phase = "rescue"
                self._new_target(obs.t)
                self.pid.reset()
            elif goal is None:
                return Command(land=True)

        if self.phase == "rescue":
            goal = self.target + [0.0, 0.0, RESCUE_Z]
            d = np.linalg.norm(goal - pos)
            if d < RESCUE_R or self._stuck(d, obs.t, RESCUE_STUCK):
                self._start_back(obs.t)

        if self.phase == "back":
            steady_gps = self.gps_since is not None and obs.t - self.gps_since >= GPS_HOLD
            goal = self._route_goal(obs)
            if steady_gps or goal is None:
                self.phase = "home"
                self._new_target(obs.t)
                self.pid.reset()

        if self.phase == "home":
            # Position corrected by GPS (kept while GPS flickers); height from the down range finder.
            pos = obs.pos + (self.gps_off if self.gps_off is not None else 0.0)
            dxy = np.linalg.norm((self.base - pos)[:2])
            if dxy < HOME_R or self._stuck(dxy, obs.t, HOME_STUCK):
                return Command(land=True)
            alt = obs.range_down if obs.range_down is not None and np.isfinite(obs.range_down) else None
            gz = pos[2] + (HOME_ALT - alt) if alt is not None else self.base[2]
            goal = np.array([self.base[0], self.base[1], gz])

        self.goal = goal
        error = goal - pos
        v = np.clip(self.pid.update(error, dt), -self.vmax, self.vmax)

        push, n, dmin = self._wall(obs)
        if obs.t < self.escape_until:
            # Escape: back toward where we came from, plus the push off the rock.
            back = (self.wps[max(0, self.i - 2)] - pos) if self.phase in ("out", "back") else -error
            back[2] = 0.0
            nb = np.linalg.norm(back)
            v = (back / nb * ESCAPE_SPEED if nb > 1e-6 else np.zeros(3))
        elif np.dot(v, n) < 0:
            v = v - np.dot(v, n) * n          # slide along the rock instead of pushing into it
        v = v + push
        vlim = np.clip(V_NEAR + (V_FAR - V_NEAR) * (dmin - 0.3) / (WALL_R + 1.2), V_NEAR, V_FAR)
        sp = np.linalg.norm(v[:2])
        if sp > vlim:
            v[:2] *= vlim / sp
        v = np.clip(v, -self.vmax, self.vmax)

        self.log.writerow([round(obs.t, 1), self.phase, self.i, *np.round(error, 3), *np.round(v, 3),
                           round(min(dmin, 99.0), 2), self.skips])

        # Nose toward the goal, so the LiDAR and the viewer's FPV camera look where we go.
        want = np.arctan2(error[1], error[0])
        turn = (want - obs.yaw + np.pi) % (2 * np.pi) - np.pi
        yaw_rate = np.clip(1.5 * turn, -YAW_RATE_MAX, YAW_RATE_MAX) if np.hypot(error[0], error[1]) > 0.5 else 0.0
        return Command(vel=v, yaw_rate=yaw_rate)

    def debug(self):
        path = self.wps[self.i:] if self.phase in ("out", "back") else np.asarray(self.goal)[None]
        return {"path": np.asarray(path).tolist(), "goal": np.asarray(self.goal).tolist(),
                "mode": f"{self.phase} wp {self.i}/{len(self.wps)} skip {self.skips}"}


Agent = PIDFollower
