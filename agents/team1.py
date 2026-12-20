"""Team1 SLAM agent: map the cave with LiDAR, explore toward the survivor, come back and land.

    python -m cavesim.run --agent agents.team1 --map rescue_easy --drones 1 --lidar lite

Everything comes from what the drone senses during this flight (no recorded route).

Localisation  odometry; outside the cave the GPS, whose error is larger, only nudges it for the landing. On the way home the odometry's vertical drift is
              corrected from the floor height recorded under each breadcrumb, and its horizontal drift by matching
              each replan's sweep to the map, which is frozen once we turn home (scan matching).
Mapping       3D log-odds voxel grid: a return adds L_HIT to its voxel, every voxel a beam crosses loses L_MISS.
Planning      every REPLAN_S a Dijkstra over passable voxels in a window round the drone. Frontiers are remembered;
              the goal is the one with the least (cost to get there + distance to the survivor). Beyond the window
              the breadcrumb graph (where we have flown) gives the way. Home: one whole-map path, then breadcrumbs.
Control       carrot on the path, P control, braking for rock seen by the live LiDAR, vertical rules for the
              LiDAR's blind cone above and the ceiling's suction.
Landing       press down onto the base under our own control; the land command (irrevocable, no position hold) only
              once the hull rests on the floor, else ground effect and turbulence carry the drone off the base.
Search        near the survivor: first places far from our track, then places the detector (6 m, +-60 deg) has
              not yet faced, from the positions and headings recorded on the way.
              Inside the search ball the drone turns at 1.2 rad/s so the detector sweeps all round as we pass.
With an inexact target (up to 20 m off) the place that shows the most new floor per second comes first, openings
              beyond the planning window compete too, and a search place chosen a third time is given up.
Dead end      far from the survivor (> 100 m), 30 s without getting 5 m nearer: frontiers near our track since
              then, or further from the survivor than we have been, cost more each second (the east corridor).
              A frontier the window could not reach from inside three times is banned, not just forgotten: else
              it came back and, just beyond the window, looked cheap again (back and forth between two of them).
Path          the way to a goal, and the way home, is the one with the least flight time, not the least length.
Speed         a carrot pulled in short near rock keeps up to twice the speed (horizontal only); with rock within
              1 m at most 2 m/s horizontally (a ledge can show up 1 m ahead in a narrow gap).
Hard hits     climbing while the nearest rock comes 0.3 m closer in 0.5 s: climb at most 0.5 m/s for 1 s, and
              not at all within 1.3 m (the LiDAR cannot see straight up; the ceiling suction did the rest). Pressing
              down onto the base: falling 0.3 m/s faster than asked (floor turbulence), brake upward.

Ideas from agents/planner.py (vDEMO), written anew here: log-odds with free-space carving, frontiers at the edge of
the known free space, no planning through unknown space, braking for rock in a tube ahead, the height-weighted
distance to the survivor (DZ_W). Sources of every idea and the version history: docs/slam_개발기록/.
"""
import csv
import heapq
import time

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra as cs_dijkstra
from scipy.spatial import cKDTree

from cavesim.api import Agent, Command, body_rotation, body_to_odom

LOG = None                # path: log every tick as CSV (the test harness sets it)

# ---- map
RES = 0.5                 # m, voxel edge
L_HIT, L_MISS = 8, 3      # log-odds steps (int8 units)
L_MIN, L_MAX = -20, 40
OCC_T, FREE_T = 8, -3     # >= OCC_T rock, <= FREE_T free, else unknown
HIT_MAX_M = 20.0          # farther returns are not added (attitude error moves them by a voxel)
CARVE_M = 12.0            # beams clear free space this far at most
CARVE_STEP = 0.35         # m between samples along a beam
DUST_M = 0.8              # near the floor, returns closer than this are rotor dust: ignored
GROW = 60                 # voxels added on each side when the grid has to grow

# ---- planning
WIN_XY, WIN_Z = 20.0, 8.0  # m, half size of the planning window
CLEAR_V = 1.5             # voxels (centre to rock centre) a passable voxel needs (~0.75 m)
REPLAN_S = 2.0
ROUTE_G_W = 0.3           # beyond the window: weight of the map cost to a breadcrumb against graph progress
IG_R, IG_N, IG_W = 3.0, 30, 10.0   # frontier voxels within IG_R m of a frontier below IG_N: up to IG_W m more
HYST_M = 5.0              # keep the current frontier goal unless another scores this much better
CENTRE_W = 1.0            # path cost x (1 + CENTRE_W / clearance in voxels): small, so paths stay straight
GOAL_MIN_M, GOAL_NEAR_W = 6.0, 10.0   # new goals nearer than this score this much per m worse (no brake-and-go)
REPLAN_NEAR_M = 4.0       # path end this close (frontier goal): plan the next goal already, keep the speed
EXTEND_M = 3.0            # carrot may run this far past a frontier path's end, along its last leg
ANCHOR_M = 20.0           # way home: re-plan from where we are to the whole-map path this far ahead (path m)
NEAR_M = 2.5              # a remembered frontier this close counts as visited: forgotten
FLOOR_OK_M = 3.0          # frontiers higher than this above the floor below them ...
FLOOR_W = 2.0             # ... cost this much per metre more (high ones are mostly ceiling the LiDAR cannot see)
MEM_CELL = 2.0            # m, frontier memory cell
GOAL_PATIENCE_S = 8.0     # s without getting 0.5 m nearer the frontier we chase: give it up for good
DZ_NEAR_M, DZ_FAR_M = 150.0, 200.0   # m across: DZ_W counts in full nearer than the first, not at all past the second
DZ_W = 5.0                # height counts this much more in the distance to the survivor: caves are stacked levels
                          # (idea and value from agents/planner.py)
DWELL_CELL = 2.0          # m, cell of the dwell map (s spent exploring in each cell)
DWELL_R = 10.0            # m: time spent this close to a frontier counts against it ...
DWELL_S = 60.0            # ... beyond this many s ...
DWELL_W = 0.5             # ... at this many m of score per s: a chamber of columns keeps making frontiers; leave it
STALL_M, STALL_S = 5.0, 30.0   # not this much nearer the survivor for this many s: a dead end; from then on the
STALL_W = 1.0             # frontiers within DWELL_R of our track since cost this much more per s, all alike
STALL_MIN_M = 100.0       # only with this much to go (across): nearer, the way may be up, which is no stall
STALL_FAR_M = 15.0        # ... and so do frontiers this much further from the survivor than we have been
MEM_FAILS = 3             # unreachable from inside the window this many times: forgotten
CRUMB_M = 2.0             # m between breadcrumbs
LINK_M = 3.0              # breadcrumbs this close are joined in the graph
TARGET_Z = 1.0            # m above the survivor we aim at
LOOK_H = 2.0              # m: before a detection, stand off this far sideways from the target (the detector
                          # sees +-60 deg off the nose: straight below it sees nothing)
LOOK_S = 10.0             # s within 3 m of the target with no detection: the target is off, search on
REVISIT_M, REVISIT_N = 2.0, 3   # a search place (within this) chosen this many times over: given up after that
STAY_M, STAY_S = 3.0, 20.0   # searching, and no further than this from one spot for this many s: give the goal up
HOLD_DZ_M, HOLD_SEARCH_S, SKIP_M = 3.5, 7.0, 3.0   # ... this far above/below it, too; a search place: this long, then
#                           the cells this near it are dropped from the search
HOLD_M, HOLD_S = 1.0, 4.0   # this near the place beside the survivor for this many s and no rescue: go on
SEARCH_MIN_M = 5.0        # search ball round the given target: at least this radius, or the stated error
SEE_M, SEE_DEG = 5.0, 50.0   # a search place is looked at once the detector (6 m, +-60 deg) had it this near, this
LOOK_DT = 0.3                # far off the nose (margin); our pose is noted every LOOK_DT s near the search ball
SEARCH_LOOK_M = 4.0       # a place within this of where we have flown counts as looked at (detector 6 m, +-60 deg)
SEARCH_LOW_M = 1.5        # search places at most this high over the floor (the detector sees +-60 deg off the nose)
RATE_R, RATE_T0 = 4.5, 4.0   # search: unseen floor within this of a place, per (time to get there + this many s)
ONWARD_S = 60.0           # s of searching after which frontiers no longer compete with the places on the map
RATE_NEW, RATE_KEEP = 150.0, 1.25   # a frontier in the ball counts as this many unseen cells; the chased one x this
RATE_H = 3.0              # m: places to look from are at most this high over the floor
EDGE_M = 2.0              # m: search this far past the stated error (our odometry is metres off by then, too)
SEARCH_SPIN = 1.2         # rad/s yaw while inside the search ball: the detector looks all round as we go
RESCUED_M = 2.7           # survivor fix this close = rescued (the rule: 3 m, in sight; a detection is in sight)

# ---- control
KP = 0.8                  # velocity command = KP * (carrot - position)
PULL_MAX = 2.0            # a carrot pulled in only for the line of sight keeps up to this much of the speed
CARROT_M = 4.0            # m ahead on the path: KP * CARROT_M (3.2) is above VMAX, so we cruise at VMAX
VMAX = 3.0               # m/s (the airframe's limit); rock ahead brakes it (BRAKE_A, BRAKE_MARGIN)
BRAKE_A = 3.0             # m/s^2 counted on for braking (25 deg tilt gives ~4.6)
BRAKE_MARGIN = 0.6        # m left in front of rock once stopped
TUBE_R = 0.5              # m, rock this close to the line ahead counts
RED_M, PUSH_V = 0.5, 0.8  # red zone: rock closer than this pushes us off at up to PUSH_V
TIGHT_M, TIGHT_V = 1.0, 2.0   # rock this close: at most this fast horizontally (a ledge can show up 1 m ahead)
YELLOW_M = 1.2            # yellow zone (the guide's turbulence distance): closing speed capped ...
CLOSE_K = 2.0             # ... at CLOSE_K * (distance - RED_M) m/s toward that rock
YELLOW_K = 40             # nearest returns checked for the closing speed
PASS_M = 0.55             # rock ahead farther than this from our line of flight is passed, not hit
PERSIST_M, PERSIST_PREV_M = 0.5, 0.85   # returns within PERSIST_M count only if BLIP_N were in the band up to
                          # PERSIST_PREV_M the tick before: real rock comes closer, phantom clusters pop up at 0.3 m
BLIP_M, BLIP_N = 0.45, 3  # returns nearer than BLIP_M count only when at least BLIP_N of them (else noise)
BEND_DEG = 25.0           # path bends sharper than this are corners: slow down before them
YAW_RATE_MAX = 0.8
STUCK_S, STUCK_M = 8.0, 1.0   # no metre closer to the goal in this long: drop the goal
VZ_MAX = 1.2              # m/s up or down
FLOOR_UP_M = 0.6          # m: closer to the floor than this, climb at 0.3 m/s (and no ceiling push below 1 m)
SUCK_VZ = 0.6             # m/s: climbing faster than this while asking for less = ceiling suction
PIN_S, PIN_HOLD_S = 0.8, 1.0   # asked down this long without going down = stuck to the ceiling: VZ_MAX down
OPEN_ALT, OPEN_H = 3.5, 20.0   # no rock mapped within OPEN_H above: stay OPEN_ALT over the floor (course rule:
                          # rock within 30 m above, else out of course)
OPEN_VZ = 0.6             # m/s up to OPEN_ALT
OPEN_ALT_GOAL = 2.2       # ... this high beside the survivor: from OPEN_ALT the rescue (3 m) is out of reach
CEIL_DOWN = 0.4           # m/s down when the map has rock within 1.25 m above (ceiling effect reaches 0.8 m)
LEAN_V, LEAN_CLEAR_M = 0.6, 2.0   # a blind climb drifts sideways to open space: the LiDAR then maps the way up
CLOSE_M, CLOSE_DR, CLOSE_CLIMB_V, CLOSE_HOLD_S = 2.0, 0.3, 0.5, 1.0   # rock closing in while we climb: slow
CLOSE_VXY = 1.0          # ... armed only below this ground speed (faster, the closing rock is a wall we pass)
CLOSE_STOP_M = 1.3        # ... and with it this close, stop climbing (0.5 m/s was still sucked up to 1.1)
SLANT_V = 1.5             # m/s across from which the way ahead and up is checked instead of straight above
VZ_BLIND = 0.3            # m/s up while the space above is not mapped free (the LiDAR cannot see up there)

# ---- home
GPS_HOLD = 1.0
MATCH_RANGE_M = 15.0      # scan matching on the way home: returns used (nearer than this) ...
MATCH_MIN_PTS = 200       # ... at least this many
MATCH_SPAN_M, MATCH_STEP_M = 1.5, 0.25   # shifts tried each replan
MATCH_CAP_V = 4.0         # clearance (voxels) counted at most per return
MATCH_REG = 0.02          # voxels per m of shift: ties go to the smaller one
MATCH_GAIN_V = 0.05       # apply only if this much better than no shift (voxels)
MATCH_K, MATCH_MAX_M = 0.5, 0.5   # apply this share of the shift found, at most this many m per replan
HOME_GAIN_M = 2.0         # a crumb is a goal home only if it leaves this much less track to go than ours
BACK_LOOK_SKIP = 2        # back_skip at which the ceiling push looks only 0.75 m up (stuck at least STUCK_S)
HOME_TAIL = 5             # track crumbs appended after it
CARROT_BACK_M = 4.0       # carrot on the way home (the head of the path is straightened on the map)
HOME_ALT, HOME_R = 2.5, 1.5   # m above the ground on the GPS leg (higher: the ground stays out of the braking tube)
ZFIX_AGE_S = 60.0         # height fix: breadcrumbs older than this (s) and within ZFIX_R across hold the floor
ZFIX_R = 1.5              # height seen there; ours should match, the difference is the odometry's vertical drift,
ZFIX_RATE = 0.1           # followed at ZFIX_RATE m/s up to ZFIX_MAX
ZFIX_MAX = 4.0
ZFIX_FLAT = 0.3           # fix only over flat floor (floor under us over ZFIX_HOLD_S and the crumbs used within
ZFIX_HOLD_S = 1.0         # ZFIX_FLAT): on a slope 1.5 m off reads the floor 0.5 m off
LAND_ALT, LAND_NEAR_M = 0.8, 4.0   # near the base come down to LAND_ALT first: from HOME_ALT the touchdown was too hard
LAND_R = 0.7              # m: land this close to the base by our GPS estimate (the GPS is off by ~1 m, up to 2.5;
                          # the rule is 3 m: from 1.5 m a 2 m GPS error landed us outside)
HOLD_VZ, CONTACT_N = 1.0, 2    # on the floor press harder, and land once it held this many ticks (no bounce)
DIVE_DV, DIVE_UP = 0.3, 0.3    # touching down: falling this much faster than asked, ask this much up instead
TOUCH_VZ, TOUCH_R = 0.6, 1.5   # press down at this speed; give up the attempt this far (m) from the base
GPS_K, GPS_ERR_M = 0.2, 2.5    # landing: trust our own position, corrected by this much of the GPS difference, or all
                               # of it beyond GPS_ERR_M (the GPS error wanders by 1 m per axis, ours is smaller)
LAND_V = 0.3              # m/s: land only this slow (a fast landing slides out of the base circle)
HOME_STUCK, HOME_GIVE_UP_M = 20.0, 2.5   # no progress this long and within this of the base: land there
GLOBAL_PAD_M = 4.0        # whole-map return plan: crop the map to the breadcrumbs' box plus this
GLOBAL_CENTRE_W = 2.0     # its cost x (1 + GLOBAL_CENTRE_W / clearance in voxels): keep to the middle
TRACK_FAR_M, TRACK_W = 2.0, 0.3   # ... and x (1 + TRACK_W per m beyond TRACK_FAR_M from our track): the map is
                          # surest where we flew
TIGHT_CLEAR_V, TIGHT_X = 3.0, 1.8   # paths: clearance (voxels) below which we fly slowly (rock within ~1.2 m) costs x
SMOOTH_CLEAR_V = 2.0      # straightened legs keep this clearance (voxels, ~1 m) unless the raw path has less
SMOOTH_LOOK = 6           # straightening: stop extending a leg after this many failed points in a row

NB6 = np.array([(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)])


# ============================================================================ map
class VoxelMap:
    """Dense int8 log-odds grid that grows as the drone goes. Cell c covers [c, c+1) * RES."""

    def __init__(self):
        self.L = None
        self.c0 = None            # global cell index of L[0, 0, 0]

    @staticmethod
    def cell(p):
        return np.floor(np.asarray(p) / RES).astype(np.int64)

    @staticmethod
    def centre(c):
        return (np.asarray(c) + 0.5) * RES

    def _fit(self, cmin, cmax):
        if self.L is None:
            self.c0 = cmin - GROW
            self.L = np.zeros(cmax - cmin + 1 + 2 * GROW, np.int8)
            return
        c1 = self.c0 + np.array(self.L.shape) - 1
        if np.all(cmin >= self.c0) and np.all(cmax <= c1):
            return
        n0 = np.where(cmin < self.c0, cmin - GROW, self.c0)
        n1 = np.where(cmax > c1, cmax + GROW, c1)
        new = np.zeros(n1 - n0 + 1, np.int8)
        o = self.c0 - n0
        s = self.L.shape
        new[o[0]:o[0] + s[0], o[1]:o[1] + s[1], o[2]:o[2] + s[2]] = self.L
        self.L, self.c0 = new, n0

    def integrate(self, free_pts, hit_pts):
        pts = np.vstack([free_pts, hit_pts]) if len(hit_pts) else free_pts
        if len(pts) == 0:
            return
        cells = self.cell(pts)
        self._fit(cells.min(0), cells.max(0))
        flat = self.L.reshape(-1)
        for c, step in ((cells[:len(free_pts)], -L_MISS), (cells[len(free_pts):], L_HIT)):
            if len(c) == 0:
                continue
            u = np.unique(np.ravel_multi_index((c - self.c0).T, self.L.shape))
            flat[u] = np.clip(flat[u].astype(np.int16) + step, L_MIN, L_MAX).astype(np.int8)

    def crop(self, cmin, size):
        """Copy of the grid from global cell cmin, `size` cells; outside the grid = unknown (0)."""
        out = np.zeros(size, np.int8)
        if self.L is None:
            return out
        a = np.maximum(cmin, self.c0)
        b = np.minimum(cmin + size, self.c0 + np.array(self.L.shape))
        if np.any(b <= a):
            return out
        sa, sb = a - cmin, b - cmin
        la, lb = a - self.c0, b - self.c0
        out[sa[0]:sb[0], sa[1]:sb[1], sa[2]:sb[2]] = self.L[la[0]:lb[0], la[1]:lb[1], la[2]:lb[2]]
        return out

    def value(self, p):
        if self.L is None:
            return 0
        c = self.cell(p) - self.c0
        if np.any(c < 0) or np.any(c >= self.L.shape):
            return 0
        return int(self.L[tuple(c)])


# ============================================================================ time-optimal paths
T_VXY, T_VZ = 3.0, 1.2    # m/s across and up/down: what a path costs is the time it takes
SLOW_M, SLOW_X = (0.75, 1.0, 1.25, 1.75), (1.8, 1.6, 1.25, 1.0)   # ... x this with rock that near (see _limit)
WIN_G = 1.00              # window costs in metres = time x T_VXY x this (keeps the balance with the frontier score)
NB13 = np.array([(x, y, z) for x in (-1, 0, 1) for y in (-1, 0, 1) for z in (-1, 0, 1) if (x, y, z) > (0, 0, 0)])


def slowdown(clear):
    return np.interp(np.asarray(clear) * RES, SLOW_M, SLOW_X)


def leg_time(d):
    d = np.asarray(d, float)
    return np.maximum(np.hypot(d[..., 0], d[..., 1]) / T_VXY, np.abs(d[..., 2]) / T_VZ)


def time_search(pas, weight, start):
    """Times from voxel `start` over the passable voxels (26 neighbours, weight = slowdown per voxel), and parents;
    both flat arrays over the grid (inf / -1: not reached). The rim of pas must be False."""
    shape = pas.shape
    flat = np.flatnonzero(pas)
    node = np.full(pas.size, -1, np.int64)
    node[flat] = np.arange(len(flat))
    w = weight.reshape(-1)[flat]
    strides = np.array([shape[1] * shape[2], shape[2], 1])
    rows, cols, cost = [], [], []
    for d in NB13:
        nb = node[flat + int(d @ strides)]
        ok = np.flatnonzero(nb >= 0)
        step = float(leg_time(d * RES)) + 0.02 * RES * float(np.linalg.norm(d))   # (the length breaks ties)
        rows.append(ok); cols.append(nb[ok]); cost.append(0.5 * (w[ok] + w[nb[ok]]) * step)
    G = coo_matrix((np.concatenate(cost), (np.concatenate(rows), np.concatenate(cols))),
                   shape=(len(flat), len(flat))).tocsr()
    s = int(node[int(np.ravel_multi_index(tuple(start), shape))])
    dist, pred = cs_dijkstra(G, directed=False, indices=s, return_predecessors=True)
    g, par = np.full(pas.size, np.inf), np.full(pas.size, -1, np.int64)
    g[flat] = dist
    has = pred >= 0
    par[flat[has]] = flat[pred[has]]
    return g, par


def chain(par, v, shape):
    out = []
    while v >= 0:
        out.append(v)
        v = int(par[v])
    return np.array(np.unravel_index(np.array(out[::-1]), shape)).T


def straighten(cells, cmin, pas, clear):
    """Drop points of a grid path while the straight leg stays passable and is no slower than what it replaces."""
    raw = VoxelMap.centre(cells + cmin)
    if len(raw) < 3:
        return raw
    cum = np.r_[0.0, np.cumsum(leg_time(np.diff(raw, axis=0)) * slowdown(clear[tuple(cells[1:].T)]))]

    def ok(i, j):
        n = int(np.linalg.norm(raw[j] - raw[i]) / (RES * 0.5)) + 2
        q = tuple((VoxelMap.cell(raw[i] + (raw[j] - raw[i]) * np.linspace(0, 1, n)[:, None]) - cmin).T)
        return bool(np.all(pas[q])) and leg_time(raw[j] - raw[i]) * slowdown(clear[q]).mean() <= cum[j] - cum[i] + 1e-6
    out, i = [raw[0]], 0
    while i < len(raw) - 1:
        j, best, miss = i + 2, i + 1, 0
        while j < len(raw) and miss < SMOOTH_LOOK:
            if ok(i, j):
                best, miss = j, 0
            else:
                miss += 1
            j += 1
        out.append(raw[best])
        i = best
    return np.array(out)


# ============================================================================ planning window
class Window:
    """Passable voxels, clearance, frontiers and one Dijkstra run, around the drone."""

    def __init__(self, vmap, pos, staging_box):
        half = np.array([WIN_XY, WIN_XY, WIN_Z])
        self.cmin = VoxelMap.cell(pos - half)
        self.size = VoxelMap.cell(pos + half) - self.cmin + 1
        L = vmap.crop(self.cmin, self.size)
        occ, free = L >= OCC_T, L <= FREE_T
        unknown = ~occ & ~free
        self.clear = ndimage.distance_transform_edt(~occ)          # voxels to the nearest rock
        pas = free & (self.clear >= CLEAR_V)
        pas[[0, -1], :, :] = pas[:, [0, -1], :] = pas[:, :, [0, -1]] = False   # keep searches inside
        self.pas = pas
        # frontier: passable with an unknown neighbour beside it
        fr = np.zeros_like(pas)
        for d in NB6[:4]:                 # sideways only: straight above/below is the LiDAR's blind cone
            fr |= np.roll(unknown, tuple(-d), axis=(0, 1, 2))
        fr &= pas
        rim = np.zeros_like(pas)                                   # the window's edge, one voxel in
        rim[[1, -2], :, :] = rim[:, [1, -2], :] = rim[:, :, [1, -2]] = True
        cand = fr | (rim & pas)
        if staging_box is not None:                                 # outdoors is not where the survivor is
            lo, hi = np.asarray(staging_box, float)
            ctr = self.centres(np.argwhere(cand))
            inside = np.all((ctr >= lo) & (ctr <= hi), axis=1)
            idx = np.argwhere(cand)[inside]
            cand[tuple(idx.T)] = False
        self.frontier, self.cand = fr, cand
        self.occ = occ
        zi = np.arange(self.size[2])[None, None, :]
        last = np.maximum.accumulate(np.where(occ, zi, -1), axis=2)     # nearest rock below, per column
        self.hfloor = np.where(last >= 0, (zi - last) * RES, 99.0)
        self.cand &= (self.hfloor >= 1.0) & (self.hfloor < 99.0)     # not down on the floor, floor seen
        self.g = None

    def centres(self, idx):
        return VoxelMap.centre(np.asarray(idx) + self.cmin)

    def index(self, p):
        i = VoxelMap.cell(p) - self.cmin
        return i if np.all(i >= 0) and np.all(i < self.size) else None

    def reached(self, p):
        """Index of p's voxel, or of a face neighbour, that the last Dijkstra run reached; else None."""
        i = self.index(p)
        if i is None or self.g is None:
            return None
        for d in np.vstack([[0, 0, 0], NB6]):
            j = i + d
            if np.all(j >= 0) and np.all(j < self.size) and np.isfinite(self.g[tuple(j)]):
                return j
        return None

    def inner(self, p, margin=2):
        i = VoxelMap.cell(p) - self.cmin
        return np.all(i >= margin) and np.all(i < self.size - margin)

    def dijkstra(self, start_p, budget=60000):
        """Costs (m) from the drone to every passable voxel it reaches; parents for the paths."""
        shape = self.size
        n = int(np.prod(shape))
        pas = self.pas.reshape(-1).copy()
        s = self.index(start_p)
        if s is None:
            self.g, self.par = np.full(n, np.inf).reshape(shape), np.full(n, -1, np.int64)
            return
        st = int(np.ravel_multi_index(tuple(s), shape))
        # The drone itself may sit too close to rock to be "passable": let it start from there.
        near = [st] + [st + int(np.ravel_multi_index(tuple(s + d), shape)) - st for d in NB6
                       if np.all(s + d >= 0) and np.all(s + d < shape)]
        for v in near:
            if not self.occ.reshape(-1)[v]:
                pas[v] = True
        pas = pas.reshape(shape)
        pas[[0, -1], :, :] = pas[:, [0, -1], :] = pas[:, :, [0, -1]] = False
        pas[tuple(s)] = True                 # (also from a voxel the map calls rock: we are there)
        self.pas_s = pas
        g, self.par = time_search(pas, slowdown(self.clear), s)
        self.g, self.st = (g * T_VXY * WIN_G).reshape(shape), st

    def path_to(self, idx):
        """The straightened path to voxel idx."""
        return straighten(chain(self.par, int(np.ravel_multi_index(tuple(idx), self.size)), self.size),
                          self.cmin, self.pas_s, self.clear)


# ============================================================================ agent
class Team1Agent(Agent):
    def __init__(self, drone_id, n_drones, info):
        super().__init__(drone_id, n_drones, info)
        self.map = VoxelMap()
        self.base = np.array(info["base"], float)
        self.target = np.array(info["target"], float)
        self.terr = float(info.get("target_error_m", 0.0) or 0.0)   # the target may be this far off
        self.entry = [np.array(p, float) for p in (info.get("entrance_route") or [])]
        self.box = info.get("staging_box")
        self.mount = np.array(info.get("lidar_mount", [0, 0, 0]), float)
        self.vmax = np.array([info["max_speed_xy"], info["max_speed_xy"], info["max_speed_z"]])
        self.phase = "enter" if self.entry else "explore"
        self.entry_i = 0
        self.crumbs, self.adj = [], []      # breadcrumb graph: positions, neighbour lists
        self.mem = {}                       # frontier memory: key -> {"p", "crumb", "fails"}
        self.near_d, self.near_at = np.inf, 0.0   # nearest to the survivor so far (across), and when
        self.stall_trail, self.stall_s = [], 0.0   # places since then, and for how long
        self.dwell = {}                     # dwell cell -> s spent exploring there
        self.looks, self.look_next = [], 0.0   # (x, y, z, yaw) near the search ball, every LOOK_DT s
        self.tried_vox = set()              # cells already checked against the looks up to looks_done
        self.seen_vox, self.looks_done = set(), 0   # voxels the detector has faced; looks already counted in
        self.banned = set()                 # memory cells reached or given up: never remembered again
        self.chase = (None, np.inf, 0.0)    # (goal key, best distance to it, when it last got 0.5 m better)
        self.path, self.goal, self.goal_kind, self.goal_key = None, None, "", None
        self.corner = None
        self.pull = 1.0
        self.back_skip = 0                  # crumbs skipped on the way home after getting stuck
        self.home_gd = None                 # breadcrumb-graph distance of every crumb to the first one
        self.hpath, self.hprog, self.htried = None, 0, False   # whole-map return path, our segment on it
        self.next_plan = 0.0
        self.win = None
        self.stay_p, self.stay_t = None, 0.0   # the watchdog's spot, and since when
        self.skips = []                     # search places held without a detection
        self.legs, self.leg = [], None      # search places chosen so far; the one we are on the way to
        self.search_t = None                # when the search began
        self.hold_t, self.too_far = None, False   # standing beside the survivor since; seen, but out of reach from there
        self.survivor = None                # detector fix, odom frame
        self.target_done, self.look_t = self.terr > SEARCH_MIN_M, None   # target place searched without a detection
        self.gps_off, self.gps_since = None, None
        self.last_t = None
        self.prev_z = None
        self.near_hist, self.close_until = [], -1.0   # (t, nearest rock) for the last 0.5 s; slow climb until
        self.prev_vzc, self.pin_s, self.unpin_t = 0.0, 0.0, -1.0   # last vz asked; s asked down without going; escape until
        self.zc = 0.0                       # height fix added to the odometry z (see ZFIX_*)
        self.dxy = np.zeros(2)              # horizontal fix added to the odometry on the way home (see MATCH_*)
        self.crumb_floor, self.crumb_t = [], []   # per breadcrumb: floor height below it, time laid
        self.P = None                       # corrected position this tick
        self.prev_band, self.close_ok = 0, False   # returns in the confirm band last tick; near returns confirmed
        self.prev_xy, self.vxy = None, 9.9   # last position (xy) and measured ground speed
        self.plan_t = -1.0
        self.zhist, self.lean = [], None    # floor heights under us (height fix); last lean direction
        self.half = 0
        self.best_d, self.best_t = np.inf, 0.0
        self.touch, self.pressed, self.contact = False, False, 0   # pressing down onto the base; ticks on the floor in a row
        self.last_goal = np.full(3, np.nan)
        self.dbg_pts = []
        self.plan_ms = 0.0
        self.log = None
        if LOG is not None:
            LOG.parent.mkdir(parents=True, exist_ok=True)
            self.log = csv.writer(LOG.open("w", newline=""))
            self.log.writerow(["t", "phase", "x", "y", "z", "gx", "gy", "gz", "kind", "vx", "vy", "vz",
                               "fwd_m", "near_m", "n_mem", "plan_ms", "cx", "cy", "cz", "rd", "vz_meas"])

    # ------------------------------------------------------------------ sensing
    def _scan(self, obs):
        """This sweep's returns in the map frame (dust near the floor left out), or None."""
        if obs.lidar_ranges is None or len(obs.lidar_ranges) == 0:
            return None
        R = body_rotation(obs.roll, obs.pitch, obs.yaw)
        origin = self.P + R @ np.asarray(obs.lidar_mount if obs.lidar_mount is not None else self.mount, float)
        r = np.asarray(obs.lidar_ranges, float)
        ok = np.isfinite(r) & (r < MATCH_RANGE_M)
        if obs.range_down is not None and np.isfinite(obs.range_down) and obs.range_down < 1.0:
            ok &= r > DUST_M
        return origin + (np.asarray(obs.lidar_dirs) @ R.T)[ok] * r[ok, None]

    def _match(self, obs, win):
        """Shift (x, y) that lays this sweep best onto the frozen map's rock: least mean distance (the window's
        clearance field, capped) over a grid of shifts; ties go to the smaller shift. The odometry drifts metres
        by the way home; flying a map we drew metres off pinned us against walls the map put across the way."""
        pts = self._scan(obs)
        if pts is None or len(pts) < MATCH_MIN_PTS:
            return
        sh = np.arange(-MATCH_SPAN_M, MATCH_SPAN_M + 1e-6, MATCH_STEP_M)
        best, best_c, c0 = None, np.inf, None
        for dx in sh:
            for dy in sh:
                i = VoxelMap.cell(pts + [dx, dy, 0.0]) - win.cmin
                inb = np.all((i >= 0) & (i < win.size), axis=1)
                if inb.mean() < 0.8:
                    continue
                c = float(np.minimum(win.clear[tuple(i[inb].T)], MATCH_CAP_V).mean()) + MATCH_REG * np.hypot(dx, dy)
                if abs(dx) < 1e-9 and abs(dy) < 1e-9:
                    c0 = c
                if c < best_c:
                    best, best_c = np.array([dx, dy]), c
        if best is None or c0 is None or c0 - best_c < MATCH_GAIN_V:
            return
        step = MATCH_K * best
        n = np.linalg.norm(step)
        if n > MATCH_MAX_M:
            step *= MATCH_MAX_M / n
        self.dxy = self.dxy + step

    def _map_update(self, obs):
        if obs.lidar_ranges is None or len(obs.lidar_ranges) == 0:
            return
        if self.phase in ("back", "home"):
            return                           # frozen on the way home: the scan is matched to it instead
        R = body_rotation(obs.roll, obs.pitch, obs.yaw)
        origin = self.P + R @ np.asarray(obs.lidar_mount if obs.lidar_mount is not None else self.mount, float)
        dirs = np.asarray(obs.lidar_dirs) @ R.T
        r = np.asarray(obs.lidar_ranges, float)
        self.half ^= 1                       # carve with half the beams per sweep (time)
        idx = np.arange(len(r))
        ok = np.isfinite(r)
        dusty = obs.range_down is not None and np.isfinite(obs.range_down) and obs.range_down < 1.0
        if dusty:
            ok &= r > DUST_M
        hit = ok & (r < HIT_MAX_M)
        hits = origin + dirs[hit] * r[hit, None]
        cv = ok & (idx % 2 == self.half)
        lim = np.minimum(r[cv], CARVE_M) - 0.6 * RES     # stop short of the voxel the return is in
        k = int(CARVE_M / CARVE_STEP)
        ts = CARVE_STEP * (np.arange(k) + 1)
        m = ts[None, :] < lim[:, None]
        free = (origin + dirs[cv][:, None, :] * ts[None, :, None])[m]
        self.map.integrate(free, hits)

    def _sense(self, obs):
        self._map_update(obs)
        for det in obs.detections:
            if det.type == "survivor":
                self.survivor = body_to_odom(obs, np.asarray(det.rel_pos)[None])[0] + [0.0, 0.0, self.zc]
        if not self.crumbs or np.linalg.norm(self.P - self.crumbs[-1]) >= CRUMB_M:
            if self.phase in ("enter", "explore"):
                self._add_crumb(self.P.copy())
                rd = obs.range_down
                ok = rd is not None and np.isfinite(rd) and rd < 4.0
                self.crumb_floor.append(self.P[2] - rd if ok else np.nan)
                self.crumb_t.append(obs.t)
        if obs.gps is None:
            self.gps_since = None
        else:
            off = np.asarray(obs.gps, float) - self.P
            self.gps_off = off if self.gps_off is None else 0.9 * self.gps_off + 0.1 * off
            if self.gps_since is None:
                self.gps_since = obs.t

    def _zfix(self, obs, dt):
        """Follow the odometry's vertical drift on the way home: the floor below breadcrumbs laid long ago
        (in the map's frame) against the floor below us now (odometry z + fix - range down)."""
        if self.phase not in ("back", "home") or not self.crumbs:
            return
        rd = obs.range_down
        if rd is None or not np.isfinite(rd) or rd > 4.0:
            self.zhist = []
            return
        p = obs.pos + [0.0, 0.0, self.zc]
        hist = [h for h in self.zhist if obs.t - h[0] <= ZFIX_HOLD_S] + [(obs.t, float(obs.pos[2] - rd))]
        self.zhist = hist
        fl = [h[1] for h in hist]
        if hist[-1][0] - hist[0][0] < 0.8 * ZFIX_HOLD_S or max(fl) - min(fl) > ZFIX_FLAT:
            return
        C = np.array(self.crumbs)
        F, T0 = np.array(self.crumb_floor), np.array(self.crumb_t)
        sel = (np.linalg.norm((C - p)[:, :2], axis=1) < ZFIX_R) & np.isfinite(F) & (obs.t - T0 > ZFIX_AGE_S)             & (np.abs(C[:, 2] - p[2]) < 4.0)
        if not np.any(sel):
            return
        Fn = np.abs(np.diff(F))                           # step to the next crumb's floor
        nb = np.maximum(np.r_[0.0, Fn], np.r_[Fn, 0.0])   # worst step to either neighbour (nan: no floor read)
        sel &= ~(nb > ZFIX_FLAT) & ~np.isnan(nb)
        if not np.any(sel) or np.ptp(F[sel]) > ZFIX_FLAT:
            return
        err = float(np.median(F[sel])) - (p[2] - rd)     # > 0: we read low against the map
        if abs(err) > 3.0:
            return                                        # not the same floor (a level above or below)
        step = float(np.clip(err, -ZFIX_RATE * dt, ZFIX_RATE * dt))
        self.zc = float(np.clip(self.zc + step, -ZFIX_MAX, ZFIX_MAX))

    def _add_crumb(self, p):
        i = len(self.crumbs)
        self.crumbs.append(p)
        self.adj.append([])
        for j in range(i):
            d = np.linalg.norm(self.crumbs[j] - p)
            if j == i - 1 or d < LINK_M:
                self.adj[i].append((j, d))
                self.adj[j].append((i, d))

    def _nearest_crumb(self, p):
        if not self.crumbs:
            return None
        return int(np.argmin(np.linalg.norm(np.array(self.crumbs) - p, axis=1)))

    def _graph(self, src):
        """Dijkstra over the breadcrumb graph: distances and parents from crumb src."""
        n = len(self.crumbs)
        dist, par = np.full(n, np.inf), np.full(n, -1)
        dist[src] = 0.0
        heap = [(0.0, src)]
        while heap:
            d, u = heapq.heappop(heap)
            if d > dist[u]:
                continue
            for v, w in self.adj[u]:
                if d + w < dist[v]:
                    dist[v], par[v] = d + w, u
                    heapq.heappush(heap, (d + w, v))
        return dist, par

    # ------------------------------------------------------------------ planning
    def _remember(self, win, pos):
        """Refresh the frontier memory with what the window shows."""
        key = lambda p: tuple(np.floor(p / MEM_CELL).astype(int))
        for k in list(self.mem):                 # inside the window and not a frontier any more: forget
            e = self.mem[k]
            if win.inner(e["p"], 3):
                i = win.index(e["p"])
                if not win.cand[tuple(i)]:
                    del self.mem[k]
        c = self._nearest_crumb(pos)
        idx = np.argwhere(win.cand)
        cp = win.centres(idx)
        n_open = cKDTree(cp).query_ball_point(cp, IG_R, return_length=True) if len(cp) else []
        for p, h, n in zip(cp, win.hfloor[tuple(idx.T)], n_open):
            k = key(p)
            if k not in self.mem and k not in self.banned:
                self.mem[k] = {"p": p, "crumb": c, "fails": 0, "h": float(h), "n": int(n)}
            elif k in self.mem:            # (a banned cell is in neither)
                self.mem[k]["h"] = float(h)
                self.mem[k]["n"] = int(n)

    def _plan(self, obs, pos):
        win = Window(self.map, pos, self.box)
        win.dijkstra(pos)
        self.win = win
        if self.phase == "back":
            self._match(obs, win)
        occ = win.centres(np.argwhere(win.occ))
        self.dbg_pts = occ[:: len(occ) // 3000 + 1] if len(occ) > 3000 else occ
        aim = self.survivor + [0, 0, TARGET_Z] if self.survivor is not None else self.target + [0, 0, TARGET_Z]

        if self.phase == "back":
            if not self.htried:
                self.htried = True
                self.hpath, self.hprog = self._global_home(pos), 0
            if self.hpath is not None and self._follow_home(pos, win):
                return
            self.hpath = None
            self._plan_home(win, pos)
            return
        self._remember(win, pos)

        # 1. the survivor's place, if a passable voxel near it is reached
        best, best_s, kind = None, np.inf, ""
        idx = np.argwhere(np.isfinite(win.g))
        if len(idx):
            ctr = win.centres(idx)
            dt = np.linalg.norm(ctr - aim, axis=1)
            if self.survivor is not None:
                near = dt < 2.0
                if self.too_far:
                    near &= np.linalg.norm(ctr - self.survivor, axis=1) < RESCUED_M - 0.3
                sc = win.g[tuple(idx.T)] + 3 * dt
            else:                                # not seen yet: a place beside it, with the target in view
                hd = np.linalg.norm((ctr - self.target)[:, :2], axis=1)
                near = (dt < 3.0) & (hd > 1.0) & (not self.target_done)
                sc = win.g[tuple(idx.T)] + 3 * np.abs(hd - LOOK_H) + 2 * np.abs(ctr[:, 2] - aim[2])
            if np.any(near):
                j = np.flatnonzero(near)[np.argmin(sc[near])]
                best, best_s, kind = ctr[j], -1.0, "target"
            # 1b. search: the target is off by up to terr (or we stood there and saw nothing). Places inside the
            # ball round it that we have not flown near yet: nearest the given position first, then nearest us.
            # (Mapped is not searched: the LiDAR sees a chamber from afar, the detector needs us in it.)
            if best is None and self.survivor is None and self._searching():
                R = self._search_r()
                inball = (np.linalg.norm(ctr - self.target, axis=1) <= R) & (win.hfloor[tuple(idx.T)] <= SEARCH_LOW_M)
                if self.skips:
                    inball &= cKDTree(np.array(self.skips)).query(ctr)[0] > SKIP_M
                if np.any(inball):
                    cells = ctr[inball]
                    un = cells[~self._faced(win, cells, idx[inball])]
                    k = np.flatnonzero((win.hfloor[tuple(idx.T)] <= RATE_H) & np.all((idx + win.cmin) % 2 == 0, axis=1))
                    if self.skips and len(k):        # (the cells round it are gone, but those further off still count)
                        k = k[cKDTree(np.array(self.skips)).query(ctr[k])[0] > SKIP_M]
                    if len(un) and len(k):
                        gain = cKDTree(un).query_ball_point(ctr[k], RATE_R, return_length=True)
                        rate = gain / (win.g[tuple(idx[k].T)] / (T_VXY * WIN_G) + RATE_T0)
                        j = int(np.argmax(rate))
                        if gain[j] > 0:
                            best, best_s, kind = ctr[k[j]], -float(rate[j]), "search"
                fk = self._onward(win, pos, obs.t, -best_s if best is not None else 0.0)
                if fk is not None:
                    best, best_s, kind, self.goal_key = self.mem[fk]["p"], -1.0, "frontier", fk

        # 2. remembered frontiers: cost to get there + straight distance to the survivor
        if best is None and self.mem:
            gdist = None
            prev_key, keep_s, keep_p, new_key = self.goal_key, np.inf, None, None
            here = self._nearest_crumb(pos)
            dw_c = (np.array(list(self.dwell.keys()), float).reshape(-1, 3) + 0.5) * DWELL_CELL
            dw_t = np.array(list(self.dwell.values()), float)
            for k, e in list(self.mem.items()):
                p = e["p"]
                if np.linalg.norm(p - pos) < NEAR_M:
                    del self.mem[k]                  # been there (and the LiDAR has seen round it)
                    self.banned.add(k)
                    continue
                i = win.index(p)
                c = win.g[tuple(i)] if i is not None and win.inner(p, 1) else np.nan
                if not np.isfinite(c) and win.inner(p, 3):   # well inside the window and not reached: no way there
                    e["fails"] += 1
                    if e["fails"] >= MEM_FAILS:
                        del self.mem[k]
                        self.banned.add(k)
                    continue
                if not np.isfinite(c) and not np.isnan(c) and k != self.goal_key:
                    continue                         # on the rim, not reached: wait till we see more of the way
                if np.isnan(c) and k != self.goal_key and np.all(np.abs(p[:2] - pos[:2]) < WIN_XY - 1.0):
                    continue                         # above or below the window only: the window searched this column,
                    # a way up shows there; the track estimate (crumb right below + straight up) was far too cheap
                if not np.isfinite(c):
                    # outside the window, or the goal we chase on the rim the search did not reach: the track's
                    # estimate (unscored there, the goal swapped away and back every replan)
                    if gdist is None:
                        gdist = self._graph(here)[0] if here is not None else None
                    if gdist is None or e["crumb"] is None or not np.isfinite(gdist[e["crumb"]]):
                        continue
                    c = gdist[e["crumb"]] + np.linalg.norm(p - self.crumbs[e["crumb"]])
                if k == self.goal_key:               # the one we chase: is the way there getting shorter? (path cost, not
                    # straight distance: backing out of a dead end to reach it is progress)
                    d = float(c)
                    ck, cbest, ct = self.chase
                    if ck != k:
                        self.chase = (k, d, obs.t)
                    elif d < cbest - 0.5:
                        self.chase = (k, d, obs.t)
                    elif obs.t - ct > GOAL_PATIENCE_S:   # chased in circles or out of reach (under the floor)
                        del self.mem[k]
                        self.banned.add(k)
                        continue
                s = c + self._aim_dist(p, aim) + FLOOR_W * max(0.0, e["h"] - FLOOR_OK_M)
                s += IG_W * max(0.0, 1.0 - e.get("n", IG_N) / IG_N)   # a crevice, not a passage mouth
                if np.linalg.norm(p - self.target) > self._search_r() + DWELL_R:   # not where the survivor is
                    near_t = float(dw_t[np.linalg.norm(dw_c - p, axis=1) < DWELL_R].sum())
                    s += DWELL_W * max(0.0, near_t - DWELL_S)
                    if self.stall_s > STALL_S and self.near_d > STALL_MIN_M and (
                            np.hypot(*(p - self.target)[:2]) > self.near_d + STALL_FAR_M
                            or np.linalg.norm(np.array(self.stall_trail) - p, axis=1).min() < DWELL_R):
                        s += STALL_W * (self.stall_s - STALL_S)
                if k != self.goal_key:               # new goals: not one right beside us (the chased one is exempt)
                    s += GOAL_NEAR_W * max(0.0, GOAL_MIN_M - float(np.linalg.norm(p - pos)))
                if k == self.goal_key:
                    keep_s, keep_p = s, p
                if s < best_s:
                    best, best_s, kind, new_key = p, s, "frontier", k
            if best is not None:
                self.goal_key = new_key
                if keep_p is not None and keep_s < best_s + HYST_M:       # not clearly better: stay the course
                    best, self.goal_key = keep_p, prev_key
        if best is None:
            self.skips = []                      # nowhere left to go: look at the dropped places again
        if kind != "search" or best is None:
            self.leg = None
        elif self.leg is None or np.linalg.norm(best - self.leg) > REVISIT_M:
            self.leg = np.asarray(best, float).copy()
            self.legs.append(self.leg)
            if sum(np.linalg.norm(q - self.leg) <= REVISIT_M for q in self.legs) >= REVISIT_N:
                self.skips.append(self.leg)          # going round in circles
        self.goal, self.goal_kind = best, kind
        if kind != "frontier":
            self.goal_key = None                 # not chasing a frontier: no patience clock on an old one
        self.path = self._route(win, pos, best) if best is not None else None
        if self.path is None and kind == "frontier":
            self._drop_goal()

    def _lean_dir(self, pos):
        """Unit xy direction with free map out to LEAN_CLEAR_M at our height and 0.5 m up (the last one while it
        stays so), else zero."""
        def clear(d):
            for r in np.arange(0.5, LEAN_CLEAR_M + 0.01, 0.5):
                for h in (0.0, 0.5):
                    if self.map.value(pos + [d[0] * r, d[1] * r, h]) > FREE_T:
                        return False
            return True
        if self.lean is not None and clear(self.lean):
            return self.lean
        for a in np.arange(8) * np.pi / 4:
            d = np.array([np.cos(a), np.sin(a)])
            if clear(d):
                self.lean = d
                return d
        self.lean = None
        return np.zeros(2)

    def _aim_dist(self, p, aim):
        """Distance left to the survivor for the frontier score: only what lies beyond the stated error counts,
        across and up separately, and height DZ_W times."""
        d = np.asarray(p) - aim
        dxy = max(0.0, float(np.hypot(d[0], d[1])) - self.terr)
        dz = max(0.0, abs(float(d[2])) - self.terr)
        return float(np.hypot(dxy, (1.0 + (DZ_W - 1.0) * self._nearness(dxy)) * dz))

    def _nearness(self, dxy):
        """1 near the survivor (across), 0 far from it."""
        return float(np.clip((DZ_FAR_M - dxy) / (DZ_FAR_M - DZ_NEAR_M), 0.0, 1.0))

    def _seen(self, c):
        """Which of the places c the detector has had in view (horizontal cone, no line-of-sight test)."""
        out = np.zeros(len(c), bool)
        if not self.looks:
            return out
        S = np.array(self.looks)
        fwd = np.c_[np.cos(S[:, 3]), np.sin(S[:, 3])]
        cos_lim = np.cos(np.radians(SEE_DEG))
        for k in range(0, len(c), 2000):
            d = c[k:k + 2000, None, :] - S[None, :, :3]
            dist = np.linalg.norm(d, axis=2)
            h = d[:, :, :2] / (np.linalg.norm(d[:, :, :2], axis=2, keepdims=True) + 1e-9)
            out[k:k + 2000] = np.any((dist < SEE_M) & ((h * fwd[None]).sum(2) > cos_lim), axis=1)
        return out

    def _onward(self, win, pos, t, beat):
        """The frontier inside the search ball worth more per second than beat (what the map offers), or None."""
        if self.search_t is None and beat <= 0.0:
            return None                              # nothing on the map to search yet: the search has not begun
        self.search_t = t if self.search_t is None else self.search_t
        if t - self.search_t > ONWARD_S:
            return None
        key, top, gdist = None, beat, None
        looked = cKDTree(np.array(self.looks)[:, :3]) if self.looks else None
        for k, e in list(self.mem.items()):
            p = e["p"]
            if np.linalg.norm(p - pos) < NEAR_M:
                del self.mem[k]
                self.banned.add(k)
                continue
            i = win.index(p)
            if e["h"] > RATE_H or np.linalg.norm(p - self.target) > self._search_r():
                continue
            if i is not None and win.inner(p, 1):
                c = float(win.g[tuple(i)])
            else:                                    # outside the window: along the track
                if gdist is None:
                    here = self._nearest_crumb(pos)
                    gdist = self._graph(here)[0] if here is not None else []
                if e["crumb"] is None or not len(gdist) or e["fails"] > 0:
                    continue
                c = float(gdist[e["crumb"]] + np.linalg.norm(p - self.crumbs[e["crumb"]]))
            if not np.isfinite(c):
                if win.inner(p, 3):                  # well inside the window and not reached: no way there
                    e["fails"] += 1
                    if e["fails"] >= MEM_FAILS:
                        del self.mem[k]
                        self.banned.add(k)
                continue
            if k == self.goal_key:                   # same patience as any frontier we chase
                if self.chase[0] != k or c < self.chase[1] - 0.5:
                    self.chase = (k, c, t)
                elif t - self.chase[2] > GOAL_PATIENCE_S:
                    del self.mem[k]
                    self.banned.add(k)
                    continue
            new = 1.0 if looked is None else float(np.clip((looked.query(p)[0] - NEAR_M) / (SEE_M - NEAR_M), 0.0, 1.0))
            r = new * RATE_NEW * min(1.0, e["n"] / IG_N) / (c / (T_VXY * WIN_G) + RATE_T0) * (RATE_KEEP if k == self.goal_key else 1.0)
            if r > top:
                key, top = k, r
        return key

    def _faced(self, win, cells, idx):
        """Which of the window's voxels (centres cells, indices idx) the detector has had in its cone, in free line."""
        keys = [tuple(k) for k in (idx + win.cmin).tolist()]
        done = np.array([k in self.seen_vox for k in keys], bool)
        fresh = np.array([k not in self.tried_vox for k in keys], bool)   # new on the map: check the old looks too
        for n, (x, y, z, yaw) in enumerate(self.looks):
            old = n < self.looks_done
            if old and not fresh.any():
                continue
            p = np.array([x, y, z])
            d = cells - p
            r = np.linalg.norm(d, axis=1)
            h = np.hypot(d[:, 0], d[:, 1]) + 1e-9
            c = np.flatnonzero(~done & (fresh | (not old)) & (r < SEE_M) & ((d[:, 0] * np.cos(yaw) + d[:, 1] * np.sin(yaw)) / h > np.cos(np.radians(SEE_DEG)))
                               & (np.abs(d[:, 2]) < r * np.sin(np.radians(SEE_DEG))))
            if len(c) == 0:
                continue
            t = np.arange(0.1, 0.9, 0.08)[None, :, None]
            q = VoxelMap.cell(p + d[c][:, None, :] * t) - win.cmin
            inside = np.all((q >= 0) & (q < win.size), axis=2)
            q = np.clip(q, 0, win.size - 1)
            free = ~(win.occ[tuple(q.reshape(-1, 3).T)].reshape(inside.shape) & inside).any(axis=1)
            done[c[free]] = True
        self.looks_done = len(self.looks)
        self.tried_vox.update(keys)
        self.seen_vox.update(k for k, s in zip(keys, done) if s)
        return done

    def _search_r(self):
        return max(SEARCH_MIN_M, self.terr + EDGE_M if self.terr > 0.0 else 0.0)

    def _searching(self):
        return self.terr > 0.0 or self.target_done

    def _route(self, win, pos, goal):
        """Path to goal over the map. In the window: the Dijkstra tree. Beyond it: to the breadcrumb the window
        reaches that is nearest the goal along the breadcrumb graph (map cost to it, weighted ROUTE_G_W, breaks
        ties). With weight 1 the crumb we are at always won: a 6-connected grid path is longer than the track."""
        i = win.index(goal)
        if i is not None and np.isfinite(win.g[tuple(i)]):
            return win.path_to(i)
        there = self._nearest_crumb(goal)
        if there is None:
            return None
        gd = self._graph(there)[0]
        best, best_s = None, np.inf
        for c, p in enumerate(self.crumbs):
            if not np.isfinite(gd[c]):
                continue
            j = win.reached(p)
            if j is None:
                continue
            sc = gd[c] + ROUTE_G_W * win.g[tuple(j)]   # progress along our track first; the map cost breaks ties
            if sc < best_s:
                best, best_s = j, sc
        if best is not None:
            path = win.path_to(best)
            if np.linalg.norm(path[-1] - pos) > 1.5:
                return path
        # No crumb leads on (e.g. up a shaft we have not flown yet): the reached cell nearest the goal.
        # Without this the crumb we are at won and the path was zero long: hover in place, replanning each tick.
        idx = np.argwhere(np.isfinite(win.g))
        if len(idx):
            ctr = win.centres(idx)
            dg = np.linalg.norm(ctr - goal, axis=1)
            j = int(np.argmin(dg + ROUTE_G_W * win.g[tuple(idx.T)]))
            if dg[j] < np.linalg.norm(pos - goal) - 1.0 and np.linalg.norm(ctr[j] - pos) > 1.5:
                return win.path_to(idx[j])
        if best is not None:
            return None
        near = self._nearest_crumb(pos)
        if near is not None and np.linalg.norm(self.crumbs[near] - pos) < 3.0:
            return np.array([pos, self.crumbs[near]])       # we are off the passable set: back onto our track
        return None

    def _drop_goal(self):
        if self.goal_kind == "frontier" and self.goal_key in self.mem:
            del self.mem[self.goal_key]
        self.path, self.goal = None, None

    def _global_home(self, pos):
        """Shortest path home over the whole map, computed once when the survivor is found. Planning costs no
        simulated time, so a big search is fine. Region: the box of our breadcrumbs (everywhere we flew) plus
        GLOBAL_PAD_M. Passable voxels as in the window; cost keeps to the middle of the passage. Returns the straightened path from pos to the first breadcrumb, or None."""
        if not self.crumbs:
            return None
        C = np.array(self.crumbs)
        cmin = VoxelMap.cell(np.minimum(C.min(0), pos) - GLOBAL_PAD_M)
        size = VoxelMap.cell(np.maximum(C.max(0), pos) + GLOBAL_PAD_M) - cmin + 1
        L = self.map.crop(cmin, size)
        occ, free = L >= OCC_T, L <= FREE_T
        clear = ndimage.distance_transform_edt(~occ).astype(np.float32)
        pas = free & (clear >= CLEAR_V)
        pas[[0, -1], :, :] = pas[:, [0, -1], :] = pas[:, :, [0, -1]] = False
        idx = lambda p: VoxelMap.cell(p) - cmin
        s, t = idx(pos), idx(C[0])
        for c in (s, t):                       # start and goal may sit too close to rock: allow them
            for d in np.vstack([[0, 0, 0], NB6]):
                j = c + d
                if np.all(j > 0) and np.all(j < size - 1) and not occ[tuple(j)]:
                    pas[tuple(j)] = True
        track = np.ones(tuple(size), bool)
        track[tuple((VoxelMap.cell(C) - cmin).T)] = False
        off = ndimage.distance_transform_edt(track) * RES
        if not pas[tuple(s)]:
            return None
        g, par = time_search(pas, slowdown(clear) * (1.0 + TRACK_W * np.maximum(0.0, off - TRACK_FAR_M)), s)
        # goal: the first breadcrumb, else the earliest breadcrumb the search reached
        for c in C:
            j = idx(c)
            if np.all(j >= 0) and np.all(j < size):
                v = int(np.ravel_multi_index(tuple(j), size))
                if np.isfinite(g[v]):
                    return np.vstack([pos, straighten(chain(par, v, size), cmin, pas, clear)])
        return None

    def _follow_home(self, pos, win=None):
        """Path = the rest of the whole-map return path from our segment on it (searched a little ahead of the
        last one, so a path passing near itself cannot make us jump), re-anchored: the window's map path from
        where we are to the farthest point of it within ANCHOR_M that the window reaches, then the rest. Flying
        the fixed path alone, a run that sagged below a steep leg stalled there. False if we are off it by > 6 m."""
        P = self.hpath
        k0, k1 = self.hprog, min(len(P) - 1, self.hprog + 30)
        if k1 <= k0:
            self.path, self.goal, self.goal_kind = P[-1:], P[-1], "home*"
            return True
        a, b = P[k0:k1], P[k0 + 1:k1 + 1]
        ab = b - a
        u = np.clip(((pos - a) * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-9), 0, 1)
        d = np.linalg.norm(a + ab * u[:, None] - pos, axis=1)
        j = int(np.argmin(d))
        if d[j] > 6.0:
            return False
        self.hprog = k0 + j
        self.path, self.goal, self.goal_kind = P[self.hprog:], P[-1], "home*"
        if win is not None and win.g is not None:
            acc, m_best, j_best = np.linalg.norm(P[self.hprog + 1] - pos) if self.hprog + 1 < len(P) else 0.0, None, None
            for m in range(self.hprog + 1, len(P)):
                if m > self.hprog + 1:
                    acc += np.linalg.norm(P[m] - P[m - 1])
                if acc > ANCHOR_M:
                    break
                if win.inner(P[m], 2):
                    jj = win.reached(P[m])
                    if jj is not None:
                        m_best, j_best = m, jj
            if m_best is not None:
                head = win.path_to(j_best)
                self.path = np.vstack([head, P[m_best + 1:]]) if m_best + 1 < len(P) else head
        return True

    def _plan_home(self, win, pos):
        """Home along our own track, as far as the map lets us cut it short.

        Goal: of the breadcrumbs the window's search reaches, the one with the least track distance left to the
        first crumb (map cost to it weighs ROUTE_G_W), and only crumbs that leave at least HOME_GAIN_M less than
        the one we are at. Track distance only ever falls, so the choice cannot swing back and forth, and where
        the outbound flight wandered (up and down a tall chamber) a lower crumb further on wins. The path is the
        straightened map path to it plus the track's next crumbs. If the window reaches no crumb that gains (a
        squeeze the map calls too tight), we fly the crumbs themselves: places we flew through."""
        self.goal, self.goal_kind = (self.crumbs[0] if self.crumbs else self.base), "home"
        here = self._nearest_crumb(pos)
        if here is None:
            self.path = np.array([pos, self.base])
            return
        gd, par = self._graph(0)
        self.home_gd = gd
        best, best_s, bc = None, np.inf, None
        for c, p in enumerate(self.crumbs):
            if gd[c] > gd[here] - HOME_GAIN_M:
                continue
            j = win.reached(p)
            if j is None:
                continue
            sc = gd[c] + ROUTE_G_W * win.g[tuple(j)]
            if sc < best_s:
                best, best_s, bc = j, sc, c
        def chain_from(c):
            out = []
            while c >= 0:
                out.append(c)
                c = par[c]
            return out
        if best is not None:
            tail = [self.crumbs[c] for c in chain_from(bc)[1:1 + HOME_TAIL]]
            head = win.path_to(best)
            self.path = np.vstack([head] + ([np.array(tail)] if tail else []))
            return
        chain = chain_from(here)
        chain = chain[min(self.back_skip, len(chain) - 1):]
        self.path = np.vstack([pos] + [self.crumbs[c] for c in chain[:HOME_TAIL + 1]])

    # ------------------------------------------------------------------ control
    def _carrot(self, pos):
        """The point CARROT_M along the path from where we are on it (projection onto the nearest segment)."""
        self.pull = 1.0
        if self.path is None or len(self.path) == 0:
            return None
        P = np.asarray(self.path, float)
        if len(P) == 1:
            return P[0]
        a, b = P[:-1], P[1:]
        ab = b - a
        L2 = np.maximum((ab * ab).sum(1), 1e-9)
        u = np.clip(((pos - a) * ab).sum(1) / L2, 0.0, 1.0)
        proj = a + ab * u[:, None]
        j = int(np.argmin(np.linalg.norm(proj - pos, axis=1)))
        self.corner, acc = None, np.linalg.norm(P[j + 1] - proj[j])
        for k in range(j + 1, len(P) - 1):           # next bend ahead: (distance to it, turn angle)
            s1, s2 = P[k] - P[k - 1], P[k + 1] - P[k]
            c = s1 @ s2 / max(np.linalg.norm(s1) * np.linalg.norm(s2), 1e-9)
            ang = float(np.arccos(np.clip(c, -1, 1)))
            if np.degrees(ang) > BEND_DEG:
                self.corner = (acc, ang)
                break
            acc += np.linalg.norm(s2)
        def walk(left):
            p = proj[j]
            for k in range(j, len(P) - 1):
                L = np.linalg.norm(P[k + 1] - p)
                if L >= left:
                    return p + (P[k + 1] - p) * (left / max(L, 1e-9)), 0.0
                left -= L
                p = P[k + 1]
            return P[-1], left
        full = CARROT_BACK_M if self.phase == "back" else CARROT_M
        # Around a bend the straight line to a far carrot cuts the inside corner, through rock: the braking
        # then stopped us dead. Pull the carrot in until the line to it stays in passable space.
        for left in (full, full / 2, full / 4):
            c, rest = walk(left)
            if self.win is None or self._chord_free(pos, c):
                break
        self.pull = min(PULL_MAX, full / left) if rest == 0 else 1.0   # (at the path's end: stop there)
        # A frontier is a place to fly through, not to stop at: past the path's end, carry on along its last
        # leg (the live LiDAR braking still stops us for rock there).
        if rest > 0 and self.phase == "explore" and self.goal_kind == "frontier" and len(P) >= 2:
            d = P[-1] - P[-2]
            n = np.linalg.norm(d)
            if n > 1e-6:
                c = P[-1] + d / n * min(rest, EXTEND_M)
        return c

    def _chord_free(self, a, b):
        n = int(np.linalg.norm(b - a) / (RES * 0.5)) + 1
        for t in np.linspace(0, 1, n + 1)[1:]:
            q = a + (b - a) * t
            if np.linalg.norm(q - a) < 0.6:          # we may sit close to rock ourselves
                continue
            i = self.win.index(q)
            if i is None:
                return True                          # past the window: cannot tell
            if not self.win.pas[tuple(i)]:
                return False
        return True

    def _limit(self, obs, v):
        """Hitbox zones around the drone, from the live LiDAR.

        ahead   rock in the tube we are about to sweep: brake so we can stop BRAKE_MARGIN short of it
        yellow  rock within YELLOW_M: only the speed *toward* it is limited (sliding past stays fast; a crash
                is a hit faster than 2 m/s into the rock, so the closing speed is what matters)
        red     rock within RED_M: pushed off
        Returns within BLIP_M count only when at least BLIP_N of them agree: single ones are noise.
        """
        if obs.lidar is None or len(obs.lidar) == 0:
            return v, np.inf, np.inf
        rel = body_to_odom(obs, obs.lidar) - obs.pos
        d = np.linalg.norm(rel, axis=1)
        dusty = obs.range_down is not None and np.isfinite(obs.range_down) and obs.range_down < 1.0
        keep = d > (DUST_M if dusty else 0.3)
        if self.phase == "home":                 # outside, over open ground: the ground below is not in the way
            keep &= rel[:, 2] > -0.6
        if np.count_nonzero(keep & (d < BLIP_M)) < BLIP_N:
            keep &= d >= BLIP_M
        n_close = int(np.count_nonzero(keep & (d < PERSIST_PREV_M)))
        n_band = int(np.count_nonzero(keep & (d >= PERSIST_M) & (d < PERSIST_PREV_M)))
        self.close_ok = n_close >= BLIP_N and (self.close_ok or self.prev_band >= BLIP_N)
        self.prev_band = n_band
        if not self.close_ok:                    # a cluster right on us that did not come in through the band: not rock
            keep &= d >= PERSIST_M
        rel, d = rel[keep], d[keep]
        if len(d) == 0:
            return v, np.inf, np.inf
        near = float(d.min())
        # ahead: braking distance
        sp = np.linalg.norm(v)
        fwd = np.inf
        if sp > 1e-6:
            u = v / sp
            along = rel @ u
            lat = np.linalg.norm(rel - along[:, None] * u, axis=1)
            hit = (along > 0) & (lat < TUBE_R)
            if np.any(hit):
                fwd = float(along[hit].min())
            vlim = max(0.3, min(VMAX, np.sqrt(2 * BRAKE_A * max(0.0, fwd - BRAKE_MARGIN))))
            if sp > vlim:
                v = v * (vlim / sp)
        # yellow: cap the closing speed toward each near return, nearest first. Rock ahead that the line we
        # fly along passes more than PASS_M away is rock we fly past, not into: left out.
        sp = np.linalg.norm(v)
        if sp > 1e-6:
            uv = v / sp
            al = rel @ uv
            passing = (al > 0) & (np.linalg.norm(rel - al[:, None] * uv, axis=1) > PASS_M)
        else:
            passing = np.zeros(len(d), bool)
        cand = np.flatnonzero((d < YELLOW_M) & ~passing)
        cand = cand[np.argsort(d[cand])][:YELLOW_K]
        if len(cand):
            U = rel[cand] / d[cand, None]
            allow = CLOSE_K * np.maximum(0.0, d[cand] - RED_M)
            for _ in range(3):                 # fix the worst offender, then look again
                ex = U @ v - allow
                k = int(np.argmax(ex))
                if ex[k] <= 1e-3:
                    break
                v = v - ex[k] * U[k]
        # red: push off
        close = d < RED_M
        if np.any(close):
            w = (RED_M - d[close]) / RED_M
            push = -(rel[close] / d[close, None] * w[:, None]).sum(0)
            n = np.linalg.norm(push)
            if n > 1e-6:
                v = v + push / n * PUSH_V * float(w.max())
        return v, fwd, near

    def _corner_limit(self, v):
        """Brake before the next bend of the path so we take it at a speed it allows; full speed on straights."""
        if self.corner is None:
            return v
        dist, ang = self.corner
        v_c = VMAX * float(np.clip(1.0 - (np.degrees(ang) - BEND_DEG) / 90.0, 0.35, 1.0))
        lim = np.sqrt(v_c ** 2 + 2 * BRAKE_A * dist)
        sp = np.linalg.norm(v)
        return v * (lim / sp) if sp > lim else v

    # ------------------------------------------------------------------ main loop
    def step(self, obs):
        if obs.landed:
            return Command()
        dt = 0.1 if self.last_t is None else max(1e-3, obs.t - self.last_t)
        self.last_t = obs.t
        self._zfix(obs, dt)
        self.P = obs.pos + np.array([self.dxy[0], self.dxy[1], self.zc])
        self._sense(obs)
        pos = self.P
        if self.prev_xy is not None:
            self.vxy = 0.7 * self.vxy + 0.3 * float(np.linalg.norm(pos[:2] - self.prev_xy)) / dt
        self.prev_xy = pos[:2].copy()
        if self.phase == "explore":
            dk = tuple(np.floor(pos / DWELL_CELL).astype(int))
            self.dwell[dk] = self.dwell.get(dk, 0.0) + dt
            d = float(np.hypot(*(self.target - pos)[:2]))
            if d < self.near_d - STALL_M:
                self.near_d, self.near_at, self.stall_trail = d, obs.t, []
            self.stall_s = obs.t - self.near_at
            if not self.stall_trail or np.linalg.norm(pos - self.stall_trail[-1]) > DWELL_CELL:
                self.stall_trail.append(pos.copy())
            if self._searching() and obs.t >= self.look_next \
                    and np.linalg.norm(pos - self.target) < self._search_r() + SEE_M:
                self.looks.append((*pos, obs.yaw))
                self.look_next = obs.t + LOOK_DT

        if self.phase == "enter":
            goal = self.entry[self.entry_i]
            if np.linalg.norm(goal - pos) < 2.0:
                self.entry_i += 1
                if self.entry_i >= len(self.entry):
                    self.phase = "explore"
                    self.next_plan = 0.0
            self.goal, self.goal_kind, self.path = goal, "entrance", np.array([pos, goal])

        if self.phase == "explore" and self.survivor is not None \
                and np.linalg.norm(self.survivor - pos) < RESCUED_M:
            self.phase = "back"
            self.next_plan = 0.0

        if self.phase == "back" and self.box is None and np.linalg.norm((self.base - pos)[:2]) < HOME_R                 and abs(self.base[2] - pos[2]) < 3.0 and self.vxy < LAND_V:
            return Command(land=True)        # a map with no outdoor staging area has no GPS: land on odometry
        if self.phase == "back":
            steady = self.gps_since is not None and obs.t - self.gps_since >= GPS_HOLD
            if steady:
                self.phase = "home"
                self.best_d, self.best_t = np.inf, obs.t

        if self.phase in ("explore", "back") and self.goal is not None:
            if self.phase == "back":             # progress = track distance left to the first crumb
                if self.home_gd is None:
                    self.home_gd = self._graph(0)[0]
                dg = self.home_gd[self._nearest_crumb(pos)]
            else:
                dg = np.linalg.norm(np.asarray(self.goal) - pos)
            if dg < self.best_d - STUCK_M:
                self.best_d, self.best_t = dg, obs.t
                if self.phase == "back":
                    self.back_skip = 0
            elif obs.t - self.best_t > STUCK_S:
                if self.phase == "explore":
                    self._drop_goal()
                    self.best_d = np.inf
                else:
                    # keep best_d: resetting it counted the next tick as progress and zeroed back_skip at once
                    self.back_skip += 2
                    self.hpath = None            # whole-map path did not work out: the breadcrumbs
                self.best_t = obs.t
                self.next_plan = 0.0

        if self.phase in ("explore", "back"):
            soon = self.phase == "explore" and self.goal_kind == "frontier" and self.path is not None                 and np.linalg.norm(self.path[-1] - pos) < REPLAN_NEAR_M and obs.t - self.plan_t > 0.5
            if obs.t >= self.next_plan or self.path is None or self._at_end(pos) or soon:
                self.plan_t = obs.t
                w0 = time.perf_counter()
                self._plan(obs, pos)
                self.plan_ms = (time.perf_counter() - w0) * 1000
                self.next_plan = obs.t + REPLAN_S
                if self.goal is not None and np.any(np.asarray(self.goal) != self.last_goal):
                    self.best_d, self.best_t = np.inf, obs.t       # a new goal: new patience
                    self.last_goal = np.asarray(self.goal).copy()

        if self.phase == "home":
            off = self.gps_off.copy() if self.gps_off is not None else np.zeros(3)
            off[:2] *= max(GPS_K, 1 - GPS_ERR_M / max(float(np.linalg.norm(off[:2])), 0.1))
            gp = self.P + off
            dxy = np.linalg.norm((self.base - gp)[:2])
            if dxy < self.best_d - 0.3:
                self.best_d, self.best_t = dxy, obs.t
            alt = obs.range_down if obs.range_down is not None and np.isfinite(obs.range_down) else None
            low = alt is None or alt < LAND_ALT + 0.3
            if dxy < LAND_R and self.vxy < LAND_V and low:
                self.touch = True
            elif dxy > TOUCH_R:
                self.touch = False                   # pushed off: up again, and once more
            self.pressed = self.touch and alt is None
            self.contact = self.contact + 1 if self.pressed and self.vxy < LAND_V else 0
            if self.contact >= CONTACT_N or (obs.t - self.best_t > HOME_STUCK and dxy < HOME_GIVE_UP_M)                     or obs.t - self.best_t > 3 * HOME_STUCK:
                return Command(land=True)
            want = LAND_ALT if dxy < LAND_NEAR_M else HOME_ALT
            gz = gp[2] + (want - alt) if alt is not None else self.base[2]
            carrot = np.array([self.base[0], self.base[1], gz]) - off
            self.goal, self.goal_kind, self.path = carrot, "land", np.array([pos, carrot])
        else:
            carrot = self._carrot(pos)

        if carrot is None:
            v = np.zeros(3)
        else:
            v = KP * (carrot - pos)
            if self.phase in ("explore", "back") and carrot is not None and self.pull > 1.0:
                v[:2] = v[:2] * self.pull   # horizontal only: a 4x climb flew us into the ceiling
            v = np.clip(v, -self.vmax, self.vmax)
        if self.phase in ("explore", "back"):
            v = self._corner_limit(v)
        v, fwd, near = self._limit(obs, v)
        sxy = float(np.hypot(v[0], v[1]))
        if self.phase != "home" and near < TIGHT_M and sxy > TIGHT_V:
            v[:2] = v[:2] * (TIGHT_V / sxy)
        v = np.clip(v, -self.vmax, self.vmax)
        v[2] = np.clip(v[2], -VZ_MAX, VZ_MAX)
        rd = obs.range_down if obs.range_down is not None and np.isfinite(obs.range_down) else np.inf
        # stuck on the way home: look only 0.75 m up (the suction reach is 0.8 m; a ceiling mapped too low after a
        # height fix kept pushing us down off a ledge we had flown over)
        look = (0.5, 0.75) if self.phase == "back" and self.back_skip >= BACK_LOOK_SKIP else (0.5, 0.75, 1.0, 1.25)
        rock_above = self.phase != "home" and any(self.map.value(pos + [0, 0, h]) >= OCC_T for h in look)
        vz_now = 0.0 if self.prev_z is None else (pos[2] - self.prev_z) / dt
        self.pin_s = self.pin_s + dt if self.prev_vzc < -0.25 and vz_now > -0.1 else 0.0
        if self.pin_s >= PIN_S:
            self.unpin_t = obs.t + PIN_HOLD_S
        if self.phase != "home" and vz_now > SUCK_VZ and vz_now > v[2] + 0.4:
            v[2] = -VZ_MAX                   # rising faster than asked: the ceiling is sucking us up, get out
        elif self.phase != "home" and obs.t < self.unpin_t and rd > FLOOR_UP_M + 0.4:
            v[2] = -VZ_MAX                   # asked down and not going down: stuck to the ceiling (guide), get off
        elif rock_above and rd > FLOOR_UP_M + 0.4:
            v[2] = min(v[2], -CEIL_DOWN)     # rock just above: the rotor wash would suck us up into it
        elif rd < FLOOR_UP_M:
            # floor right below: up a little (rotor dust maps as 'rock above': pushing down from it pins us to the
            # floor) -- but not with rock within 1.75 m above (in a low crevice that is the ceiling's suction)
            if not any(self.map.value(pos + [0, 0, h]) >= OCC_T for h in (0.5, 0.75, 1.0, 1.25, 1.5, 1.75)):
                v[2] = max(v[2], 0.3)
            else:
                v[2] = 0.0
        at_goal = self.phase == "explore" and self.goal_kind == "target" and self.goal is not None \
            and np.hypot(*(np.asarray(self.goal) - pos)[:2]) < 4.0
        open_alt = OPEN_ALT_GOAL if at_goal else OPEN_ALT
        if self.phase in ("explore", "back") and rd < open_alt and v[2] < 0.3 and not rock_above \
                and not any(self.map.value(pos + [0, 0, h]) >= OCC_T for h in np.arange(1.0, OPEN_H + 0.1, 0.5)):
            v[2] = max(v[2], OPEN_VZ if rd < open_alt - 0.4 else 0.0)   # open above: stay up
        self.near_hist = [h for h in self.near_hist if h[0] >= obs.t - 0.55] + [(obs.t, near)]
        if self.phase != "home" and v[2] > CLOSE_CLIMB_V and near < CLOSE_M and self.vxy < CLOSE_VXY \
                and self.near_hist[0][0] <= obs.t - 0.45 and self.near_hist[0][1] - near > CLOSE_DR:
            self.close_until = obs.t + CLOSE_HOLD_S
        if self.phase != "home" and obs.t < self.close_until:
            v[2] = min(v[2], CLOSE_CLIMB_V if near >= CLOSE_STOP_M else 0.0)   # climbing into rock the LiDAR cannot see above: hard hits
        if v[2] > VZ_BLIND and self.phase != "home":
            above = [self.map.value(pos + [0, 0, h]) for h in (0.75, 1.25)]
            if any(a > FREE_T for a in above) and not (self.vxy >= SLANT_V and np.hypot(v[0], v[1]) >= SLANT_V and all(
                    self.map.value(pos + v * s + [0, 0, h]) <= FREE_T for s in (0.3, 0.6, 0.9) for h in (0.0, 0.5))):
                if v[2] >= 2 * VZ_BLIND and np.hypot(v[0], v[1]) < LEAN_V:
                    v[:2] += LEAN_V * self._lean_dir(pos)
                v[2] = VZ_BLIND
            else:
                self.lean = None

        if self.phase == "home" and self.touch:
            v[2] = -HOLD_VZ if self.pressed else (DIVE_UP if vz_now < -TOUCH_VZ - DIVE_DV else -TOUCH_VZ)                         # past the floor rules above, against the ground effect
        off = np.abs(np.asarray(self.goal) - pos) if self.goal is not None else np.full(3, np.inf)
        if self.phase == "explore" and self.goal_kind in ("target", "search") \
                and np.hypot(off[0], off[1]) < HOLD_M and off[2] < HOLD_DZ_M:
            self.hold_t = obs.t if self.hold_t is None else self.hold_t
            if obs.t - self.hold_t > (HOLD_S if self.goal_kind == "target" else HOLD_SEARCH_S):
                if self.goal_kind == "search":
                    self.skips.append(np.asarray(self.goal, float).copy())
                elif self.survivor is None:
                    self.target_done = True
                else:
                    self.too_far = True
                self.hold_t, self.next_plan = None, 0.0
        else:
            self.hold_t = None
        if self.phase == "explore" and self.survivor is None and self._searching() \
                and np.linalg.norm(self.target - pos) < self._search_r() + SEE_M:
            if self.stay_p is None or np.linalg.norm(pos - self.stay_p) > STAY_M:
                self.stay_p, self.stay_t = pos.copy(), obs.t
            elif obs.t - self.stay_t > STAY_S:
                self.skips.append(pos.copy())
                if self.goal is not None:
                    self.skips.append(np.asarray(self.goal, float).copy())
                if self.goal_key in self.mem:
                    del self.mem[self.goal_key]
                    self.banned.add(self.goal_key)
                self.stay_t, self.next_plan = obs.t, 0.0
        else:
            self.stay_p = None
        yaw_rate = 0.0
        to_t = self.target - pos
        if self.phase == "explore" and self.survivor is None and not self.target_done                 and np.linalg.norm(to_t) < 8.0:
            if np.linalg.norm(to_t) < 3.0:       # here and still nothing: give it LOOK_S, then search on
                self.look_t = obs.t if self.look_t is None else self.look_t
                if obs.t - self.look_t > LOOK_S:
                    self.target_done = True
                    self.next_plan = 0.0
            if np.hypot(*to_t[:2]) > 0.3:        # keep the target in the detector's view
                turn = (np.arctan2(to_t[1], to_t[0]) - obs.yaw + np.pi) % (2 * np.pi) - np.pi
                yaw_rate = float(np.clip(1.5 * turn, -YAW_RATE_MAX, YAW_RATE_MAX))
            else:
                yaw_rate = YAW_RATE_MAX
        elif self.phase == "explore" and self.survivor is None and self._searching()                 and np.linalg.norm(to_t) < self._search_r():
            yaw_rate = SEARCH_SPIN               # inside the search ball: turn the detector all the way round
        elif carrot is not None and np.hypot(*(carrot - pos)[:2]) > 0.5:
            want = np.arctan2(carrot[1] - pos[1], carrot[0] - pos[0])
            turn = (want - obs.yaw + np.pi) % (2 * np.pi) - np.pi
            yaw_rate = float(np.clip(1.5 * turn, -YAW_RATE_MAX, YAW_RATE_MAX))

        if self.log is not None:
            g = self.goal if self.goal is not None else [np.nan] * 3
            self.log.writerow([round(obs.t, 1), self.phase, *np.round(pos, 2), *np.round(g, 2), self.goal_kind,
                               *np.round(v, 2), round(min(fwd, 99), 2), round(min(near, 99), 2), len(self.mem),
                               round(self.plan_ms), *(np.round(carrot, 2) if carrot is not None else [np.nan] * 3),
                               round(min(rd, 99), 2), round(vz_now, 2)])
        self.hud = (v.copy(), fwd, near, rd, carrot, obs.t)   # for debug() only
        self.prev_z = pos[2]
        self.prev_vzc = float(v[2])
        return Command(vel=v, yaw_rate=yaw_rate)

    def _at_end(self, pos):
        return self.path is not None and np.linalg.norm(self.path[-1] - pos) < 1.0

    # ------------------------------------------------------------------ viewer
    def debug(self):
        out = {"mode": f"{self.phase} {self.goal_kind} mem {len(self.mem)} plan {self.plan_ms:.0f} ms"}
        if self.path is not None:
            out["path"] = np.asarray(self.path).tolist()
        if self.goal is not None:
            out["goal"] = np.asarray(self.goal).tolist()
        if len(self.dbg_pts):
            out["points"] = np.asarray(self.dbg_pts).tolist()
        hud = getattr(self, "hud", None)
        if hud is not None:
            v, fwd, near, rd, carrot, t = hud
            r = lambda a: None if a is None else np.round(np.asarray(a, float), 2).tolist()
            f = lambda x: None if not np.isfinite(x) else round(float(x), 2)
            out["hud"] = {"t": round(float(t), 1), "phase": self.phase, "kind": self.goal_kind,
                          "pos": r(self.P), "v": r(v), "fwd": f(fwd), "near": f(near), "rd": f(rd),
                          "carrot": r(carrot), "target": r(self.target), "terr": self.terr,
                          "survivor": r(self.survivor), "base": r(self.base), "mem": len(self.mem)}
        if self.win is not None and self.plan_t != getattr(self, "viz_plan_t", None):
            self.viz_plan_t = self.plan_t       # one packet per replan (never read by the flight)
            w = self.win
            out["plan"] = {"t": round(float(self.plan_t), 1), "lo": w.cmin.tolist(),
                           "hi": (w.cmin + w.size - 1).tolist(),
                           "vox": (np.argwhere(w.occ) + w.cmin).reshape(-1).tolist(),
                           "front": [np.round(e["p"], 1).tolist() for e in self.mem.values()]}
        return out


Agent = Team1Agent
