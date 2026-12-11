"""Your code for the AV branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

The names and signatures of ``astar``, ``quintic_lane_change``, ``pid_step``, ``pure_pursuit``, ``stanley``,
``mpc_step`` and ``Controller`` are the same as in ``avsim/stubs.py`` (see ``avsim/docs`` in the AV-SIM repo).
Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.

TODO 1  bicycle_step, turning_radius          kinematics
TODO 2  astar, plan_parking                   grid planning (parking lot)
TODO 3  quintic_lane_change, min_duration     trajectory for a lane change
TODO 4  pid_step                              speed control
TODO 5  pure_pursuit, stanley                 steering laws
TODO 6  LaneKeeper                            closed loop in one lane
TODO 7  Controller                            full highway driver (lane changes + traffic)
Bonus   mpc_step, safety_filter
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .scaffold import DriverScaffold, curve_speed

__all__ = ["bicycle_step", "turning_radius", "astar", "inflate", "plan_parking", "quintic_lane_change",
           "min_duration", "resample", "fillet", "pid_step", "pure_pursuit", "stanley", "LaneKeeper", "Controller", "mpc_step",
           "safety_filter", "WHEELBASE", "MAX_STEER"]

WHEELBASE = 2.8   # m, same car as avsim.vehicle.CAR
MAX_STEER = 0.55  # rad


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ============================================================================ TODO 1 · kinematics
def bicycle_step(state, steer: float, accel: float, dt: float = 0.05, wheelbase: float = WHEELBASE):
    """One Euler step of the kinematic bicycle, reference point at the centre of the car (``lr = L / 2``).

    ``beta = atan(lr / L * tan(steer))``; ``x += v cos(yaw + beta) dt``; ``y += v sin(yaw + beta) dt``;
    ``yaw += v / lr * sin(beta) dt``; ``v = max(0, v + accel dt)``. (The engine ``avsim.vehicle.step_bicycle``
    uses the midpoint of ``v`` and ``yaw`` instead, so after 5 s the two differ by ~0.2 m: integration error.)

    Args:
        state: ``[x, y, yaw, v]``.
        steer: Front-wheel angle (rad), already within limits.
        accel: Acceleration (m/s^2).

    Returns:
        New ``np.array([x, y, yaw, v])``.
    """
    # BEGIN TODO 1
    x, y, yaw, v = (float(s) for s in state)
    lr = wheelbase / 2.0                                    # reference point at the centre of the car
    beta = math.atan(lr / wheelbase * math.tan(steer))      # slip angle of the reference point
    return np.array([x + v * math.cos(yaw + beta) * dt,
                     y + v * math.sin(yaw + beta) * dt,
                     yaw + v / lr * math.sin(beta) * dt,
                     max(0.0, v + accel * dt)])             # speed never negative
    # END TODO 1


def turning_radius(steer: float, wheelbase: float = WHEELBASE) -> float:
    """Radius (m) of the circle driven by the rear axle at a constant steering angle: ``L / tan(steer)``.

    Returns ``inf`` for ``steer == 0``; the sign follows the steering (positive = left).
    """
    # BEGIN TODO 1
    if steer == 0.0:
        return math.inf
    return wheelbase / math.tan(steer)                      # sign follows steer (positive = left)
    # END TODO 1


# ============================================================================ TODO 2 · grid planning
def inflate(grid, radius_cells: int):
    """Grow obstacles by ``radius_cells`` (disc kernel) so the car can be planned as a point. Given."""
    g = np.asarray(grid, bool)
    out = g.copy()
    r = int(radius_cells)
    H, W = g.shape
    for dr in range(-r, r + 1):
        for dc in range(-r, r + 1):
            if dr * dr + dc * dc > r * r + 0.5 or (dr == 0 and dc == 0):
                continue
            src = g[max(0, -dr):H - max(0, dr), max(0, -dc):W - max(0, dc)]
            out[max(0, dr):H - max(0, -dr), max(0, dc):W - max(0, -dc)] |= src
    return out


def astar(blocked, start, goal):
    """A* between two ``(row, col)`` cells of a boolean grid (``True`` = blocked).

    8-connected moves (cost 1 straight, sqrt(2) diagonal), Euclidean heuristic, and no corner cutting:
    a diagonal move is forbidden when either of the two cells it passes between is blocked.

    Returns:
        List of ``(row, col)`` from start to goal (both included), or ``None`` if unreachable.
    """
    # BEGIN TODO 2
    blocked = np.asarray(blocked, bool)
    H, W = blocked.shape
    start, goal = tuple(start), tuple(goal)
    for r, c in (start, goal):
        if not (0 <= r < H and 0 <= c < W) or blocked[r, c]:
            return None

    def h(n):  # Euclidean distance: admissible and consistent for 8-connected moves
        return math.hypot(n[0] - goal[0], n[1] - goal[1])

    g = {start: 0.0}
    parent = {}
    pq = [(h(start), 0.0, start)]
    while pq:
        _, gn, node = heapq.heappop(pq)
        if gn > g[node]:
            continue                                        # stale queue entry
        if node == goal:
            path = [node]
            while node in parent:
                node = parent[node]
                path.append(node)
            return path[::-1]
        r, c = node
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if not (dr or dc):
                    continue
                nr, nc = r + dr, c + dc
                if not (0 <= nr < H and 0 <= nc < W) or blocked[nr, nc]:
                    continue
                if dr and dc and (blocked[r, nc] or blocked[nr, c]):
                    continue                                # no corner cutting
                ng = gn + (math.sqrt(2.0) if dr and dc else 1.0)
                if ng < g.get((nr, nc), math.inf):
                    g[(nr, nc)] = ng
                    parent[(nr, nc)] = node
                    heapq.heappush(pq, (ng + h((nr, nc)), ng, (nr, nc)))
    return None
    # END TODO 2


def plan_parking(env, margin_cells: int = 1, margin: float = 0.3, radius: float = 3.0, spacing: float = 0.25):
    """Path from ``env.start`` to ``env.goal`` in a ``parking_aa`` scenario.

    Steps: inflate the grid by ``margin_cells + 1`` (fall back to thinner margins if no path), free the
    start and goal cells, run ``astar``, convert cells to their centres in metres, pin the first and last
    point to the exact start and goal, then remove waypoints while the straight shortcut stays clear
    (every 0.25 m the car footprint ``env.pose_free(x, y, heading)`` is free, also shifted ``margin`` m to
    either side),
    round every corner with the given ``fillet`` (arc of ``radius`` m, so curvature <= 1/radius where the
    arc fits; ``env.check_path`` wants <= 0.40 1/m) and resample every ``spacing`` metres: the built-in follower looks for the NEAREST waypoint, so a
    sparse path cannot be followed.

    Returns:
        ``(n, 2)`` array of ``[x, y]`` (m), or ``None``.
    """
    # BEGIN TODO 2
    cell = env.cell
    s_cell = env.cell_of(env.start[0], env.start[1])
    g_cell = env.cell_of(env.goal[0], env.goal[1])
    cells = None
    for m in range(margin_cells + 1, -1, -1):               # thinner margins if no path
        blocked = inflate(env.grid, m)
        blocked[s_cell] = False                             # start / goal may sit inside the inflated zone
        blocked[g_cell] = False
        cells = astar(blocked, s_cell, g_cell)
        if cells is not None:
            break
    if cells is None:
        return None
    # cell (row, col) -> centre (x, y) in metres; pin the ends to the exact start / goal
    pts = [np.array([(c + 0.5) * cell, (r + 0.5) * cell]) for r, c in cells]
    pts[0] = np.array(env.start[:2], float)
    pts[-1] = np.array(env.goal[:2], float)
    pts = [p for i, p in enumerate(pts) if i == 0 or np.hypot(*(p - pts[i - 1])) > 1e-6]  # fillet needs non-zero legs
    if len(pts) < 2:
        return None

    def clear(a, b):  # straight shortcut a->b free for the footprint, also shifted +-margin sideways
        d = b - a
        L = float(np.hypot(*d))
        yaw = math.atan2(d[1], d[0])
        n = np.array([-d[1], d[0]]) / L
        for t in np.linspace(0.0, L, max(2, int(math.ceil(L / 0.25)) + 1)):
            q = a + d * (t / L)
            for off in (0.0, margin, -margin):
                if not env.pose_free(q[0] + n[0] * off, q[1] + n[1] * off, yaw):
                    return False
        return True

    keep, i = [pts[0]], 0
    while i < len(pts) - 1:                                 # greedy: jump to the farthest visible waypoint
        j = len(pts) - 1
        while j > i + 1 and not clear(pts[i], pts[j]):
            j -= 1
        keep.append(pts[j])
        i = j
    path = fillet(np.array(keep), radius, env.pose_free)
    return resample(path, spacing)
    # END TODO 2


def fillet(path, radius: float, free, step: float = 0.25):
    """Replace each corner of a polyline by a circular arc tangent to both legs. Given.

    The arc radius is ``radius``, smaller if a leg is too short (an arc may use at most half of a middle
    leg and all but 0.5 m of a first or last leg) or if ``free(x, y, heading)`` fails on the arc; a corner
    whose radius drops under 1 m is kept sharp.
    """
    p = np.asarray(path, float)
    if len(p) < 3:
        return p
    out = [p[0]]
    for i in range(1, len(p) - 1):
        a, c, b = p[i - 1], p[i], p[i + 1]
        l1, l2 = np.hypot(*(c - a)), np.hypot(*(b - c))
        u1, u2 = (c - a) / l1, (b - c) / l2
        cross = u1[0] * u2[1] - u1[1] * u2[0]
        theta = math.atan2(abs(cross), float(u1 @ u2))  # turning angle
        if theta < 1e-3:
            out.append(c)
            continue
        cap1 = l1 - 0.5 if i == 1 else 0.5 * l1
        cap2 = l2 - 0.5 if i == len(p) - 2 else 0.5 * l2
        r = min(radius, max(min(cap1, cap2), 0.0) / math.tan(theta / 2))
        arc = None
        while r >= 1.0:
            t = r * math.tan(theta / 2)
            start = c - u1 * t
            normal = np.array([-u1[1], u1[0]]) * math.copysign(1.0, cross)
            centre = start + normal * r
            n = max(2, int(math.ceil(r * theta / step)))
            phi0 = math.atan2(*(start - centre)[::-1])
            phis = phi0 + math.copysign(1.0, cross) * theta * np.arange(n + 1) / n
            cand = centre + r * np.stack([np.cos(phis), np.sin(phis)], axis=1)
            heads = phis + math.copysign(math.pi / 2, cross)
            if all(free(q[0], q[1], h) for q, h in zip(cand, heads)):
                arc = cand
                break
            r *= 0.7
        out.extend(arc if arc is not None else [c])
    out.append(p[-1])
    return np.array(out)




def resample(path, spacing: float = 0.25):
    """Points every ``spacing`` metres along a polyline (first and last point kept). Given."""
    p = np.asarray(path, float)
    cum = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    if cum[-1] < 1e-9:
        return p[:1].copy()
    s = np.append(np.arange(0.0, cum[-1], spacing), cum[-1])
    return np.stack([np.interp(s, cum, p[:, 0]), np.interp(s, cum, p[:, 1])], axis=1)


# ============================================================================ TODO 3 · lane change
def quintic_lane_change(road, s0: float, d0: float, d_dot0: float, d1: float, v: float, T: float, dt: float = 0.1):
    """Lateral quintic ``d(t) = sum c_i t^i`` from ``d0`` to ``d1`` in ``T`` seconds at constant speed ``v``.

    Boundary conditions: ``d(0) = d0``, ``d'(0) = d_dot0``, ``d''(0) = 0``, ``d(T) = d1``, ``d'(T) = d''(T) = 0``.
    Sample ``t = 0, dt, ..., T``; ``s = s0 + v t``; ``xy`` from ``road.to_xy(s, d)``.

    Returns:
        dict ``t, s, d, xy (n, 2), jerk_cost`` (``sum(d'''(t)^2) * dt``) and ``coeffs`` (6,), lowest order first.
    """
    # BEGIN TODO 3
    t = np.arange(0.0, T + 1e-9, dt)
    # c0..c2 from the start conditions; c3..c5 solve d(T) = d1, d'(T) = 0, d''(T) = 0
    c0, c1, c2 = d0, d_dot0, 0.0
    A = np.array([[T ** 3, T ** 4, T ** 5],
                  [3 * T ** 2, 4 * T ** 3, 5 * T ** 4],
                  [6 * T, 12 * T ** 2, 20 * T ** 3]])
    b = np.array([d1 - (c0 + c1 * T + c2 * T ** 2), -(c1 + 2 * c2 * T), -2 * c2])
    c3, c4, c5 = np.linalg.solve(A, b)
    coeffs = np.array([c0, c1, c2, c3, c4, c5])
    d = np.polyval(coeffs[::-1], t)
    jerk = 6 * c3 + 24 * c4 * t + 60 * c5 * t ** 2          # third derivative of d(t)
    s = s0 + v * t
    x, y, _ = road.to_xy(s, d)
    return {"t": t, "s": s, "d": d, "xy": np.stack([x, y], axis=1),
            "jerk_cost": float(np.sum(jerk ** 2) * dt), "coeffs": coeffs}
    # END TODO 3


def min_duration(D: float, a_lat_max: float = 2.0, j_lat_max: float = 4.0) -> float:
    """Shortest ``T`` (s) for a rest-to-rest quintic of lateral size ``|D|`` (m) that respects both limits.

    For that quintic the peak lateral acceleration is ``10 / sqrt(3) * D / T^2`` and the peak jerk is
    ``60 * D / T^3`` (derive them: maxima of ``d''`` and ``d'''``).
    """
    # BEGIN TODO 3
    D = abs(D)
    # a_peak = 10/sqrt(3) D / T^2 <= a_lat_max and j_peak = 60 D / T^3 <= j_lat_max: take the larger T
    T_acc = math.sqrt(10.0 / math.sqrt(3.0) * D / a_lat_max)
    T_jerk = (60.0 * D / j_lat_max) ** (1.0 / 3.0)
    return float(max(T_acc, T_jerk))
    # END TODO 3


# ============================================================================ TODO 4 · PID
def pid_step(state, err: float, dt: float, kp: float, ki: float = 0.0, kd: float = 0.0,
             limit: float = float("inf"), i_limit: float = float("inf")):
    """One PID step without hidden state; ``state = (integral, previous_error)``, start with ``(0.0, None)``.

    ``integral`` is clamped to ``[-i_limit, i_limit]`` (anti wind-up); the derivative is 0 on the first call;
    ``u = kp e + ki integral + kd de/dt`` is clipped to ``[-limit, limit]``.

    Returns:
        ``(u, (integral, err))``.
    """
    # BEGIN TODO 4
    integral, prev = state
    integral = float(np.clip(integral + err * dt, -i_limit, i_limit))     # anti wind-up: clamp the integral
    deriv = 0.0 if prev is None else (err - prev) / dt                      # no derivative kick on the first call
    u = kp * err + ki * integral + kd * deriv
    return float(np.clip(u, -limit, limit)), (integral, err)
    # END TODO 4


# ============================================================================ TODO 5 · steering laws
def pure_pursuit(pose, target, wheelbase: float = WHEELBASE) -> float:
    """Steering (rad) that puts a bicycle at ``pose = (x, y, yaw)`` on a circle through ``target = (x, y)``.

    With ``(lx, ly)`` the target in the car frame and ``l^2 = lx^2 + ly^2``: ``atan2(2 L ly, l^2)`` (0 if ``l^2 < 1e-6``).
    """
    # BEGIN TODO 5
    x, y, yaw = (float(q) for q in pose)
    dx, dy = float(target[0]) - x, float(target[1]) - y
    lx = math.cos(yaw) * dx + math.sin(yaw) * dy            # target in the car frame
    ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
    l2 = lx * lx + ly * ly
    if l2 < 1e-6:
        return 0.0
    return math.atan2(2.0 * wheelbase * ly, l2)
    # END TODO 5


def stanley(pose, v: float, path_xy, path_yaw, k: float = 1.2, k_soft: float = 1.0, wheelbase: float = WHEELBASE) -> float:
    """Stanley steering (rad) measured at the front axle (``pose`` is the car centre, front = centre + L/2).

    Nearest path point ``p`` to the front axle; cross-track error ``e`` positive when the axle is LEFT of the path;
    return ``wrap(path_yaw[p] - yaw) + atan2(-k e, v + k_soft)``.
    """
    # BEGIN TODO 5
    x, y, yaw = (float(q) for q in pose)
    path_xy, path_yaw = np.asarray(path_xy, float), np.asarray(path_yaw, float)
    # error is measured at the FRONT axle, not at the car centre
    fx, fy = x + 0.5 * wheelbase * math.cos(yaw), y + 0.5 * wheelbase * math.sin(yaw)
    p = int(np.argmin((path_xy[:, 0] - fx) ** 2 + (path_xy[:, 1] - fy) ** 2))
    ph = float(path_yaw[p])
    # signed cross-track error: positive when the axle is to the LEFT of the path direction
    e = -math.sin(ph) * (fx - path_xy[p, 0]) + math.cos(ph) * (fy - path_xy[p, 1])
    return _wrap(ph - yaw) + math.atan2(-k * e, v + k_soft)
    # END TODO 5


# ============================================================================ TODO 6 · lane keeper
class LaneKeeper:
    """Keeps the lane the car starts in at ``v_set`` (curve speed limit applied), no lane changes.

    Args:
        road: ``avsim.road.Road``.
        v_set: Cruise speed (m/s).
        law: ``'stanley'`` or ``'pure_pursuit'``.
        k: Stanley gain.
        ld_gain: Pure-pursuit look-ahead ``max(ld_min, ld_gain * v)`` (m).
        ld_min: Minimum look-ahead (m).
        ff: Add curvature feed-forward ``atan(L * kappa)`` to Stanley.
        kp_v, ki_v: PI gains of the speed loop (``pid_step``).

    ``LaneKeeper(...)(obs) -> (steer, accel)``.
    """

    def __init__(self, road, v_set: float = 23.0, law: str = "stanley", k: float = 1.2, ld_gain: float = 0.5,
                 ld_min: float = 4.0, ff: bool = True, kp_v: float = 0.6, ki_v: float = 0.05):
        if law not in ("stanley", "pure_pursuit"):
            raise ValueError("law must be 'stanley' or 'pure_pursuit'")
        self.road, self.v_set, self.law, self.k = road, v_set, law, k
        self.ld_gain, self.ld_min, self.ff, self.kp_v, self.ki_v = ld_gain, ld_min, ff, kp_v, ki_v
        self.lane_d = None
        self.pid = (0.0, None)

    def __call__(self, obs):
        # BEGIN TODO 6
        x, y, yaw, v = (float(q) for q in obs["ego"][:4])
        s, d, _ = (float(q) for q in obs["frenet"])
        if self.lane_d is None:                                 # remember the lane we start in
            self.lane_d = float(self.road.lane_d(self.road.lane_index(d)))
        road = self.road
        kappa_r = float(road.curvature_at(s))
        kappa = kappa_r / (1.0 - kappa_r * self.lane_d)         # curvature of the lane centre line (offset lane_d)
        if self.law == "stanley":
            ss = s + np.arange(-10.0, 30.0, 0.5)                # lane centre line around the car
            px, py, pyaw = road.to_xy(ss, self.lane_d)
            steer = stanley((x, y, yaw), max(v, 0.0), np.stack([px, py], axis=1), pyaw, k=self.k)
            if self.ff:
                steer += math.atan(WHEELBASE * kappa)           # curvature feed-forward
        else:
            ld = max(self.ld_min, self.ld_gain * v)
            tx, ty, _ = road.to_xy(s + ld, self.lane_d)         # look-ahead point on the lane centre
            steer = pure_pursuit((x, y, yaw), (float(tx), float(ty)))
        steer = float(np.clip(steer, -MAX_STEER, MAX_STEER))
        # speed: PI towards the curve-limited set speed
        err = curve_speed(road, s, self.v_set) - v
        accel, self.pid = pid_step(self.pid, err, 0.05, self.kp_v, self.ki_v, limit=3.0, i_limit=20.0)
        return steer, float(accel)
        # END TODO 6


# ============================================================================ TODO 7 · full driver
class Controller(DriverScaffold):
    """Driver for ``drive_course``: ``Controller(road)(obs) -> (steer_rad, accel_mps2, extras)``.

    Given by the scaffold: ``perceive``, ``lead_gap``, ``lane_is_safe``, ``blocked_ahead``, ``speed_command``.
    You write the behaviour: when to change lane (a slower car blocks us and the target lane is safe; go back
    right when the right lane is free), the lateral plan (``quintic_lane_change`` with ``T = max(t_lc,
    min_duration(...))``) and the tracking (Stanley on the planned ``d`` + curvature feed-forward).
    """

    def __init__(self, road, v_set: float = 23.0, t_lc: float = 4.5, k_lat: float = 1.5, k_soft: float = 2.0,
                 **scaffold_kw):
        super().__init__(road, v_set, t_lc, **scaffold_kw)   # e.g. j_brake, j_up
        self.k_lat, self.k_soft = k_lat, k_soft
        self.plan = None       # dict from quintic_lane_change while a lane change is running
        self.target = None     # lane index we are driving in / towards
        self.accel = 0.0
        self.cooldown = 0.0    # seconds before another lane change may start

    def _d_ref(self, t, lane_d):
        """Lateral reference (m) at time ``t``: the running quintic, else the target lane centre (no side effects)."""
        # BEGIN TODO 7
        if self.plan is None:
            return float(lane_d)
        tau = t - self.plan["t0"]
        if tau >= self.plan["t"][-1]:                           # plan finished: sit on the target lane centre
            return float(lane_d)
        return float(np.polyval(self.plan["coeffs"][::-1], max(tau, 0.0)))
        # END TODO 7

    def _decide(self, obs, s, d, v, acts):
        """Pick the target lane; start a quintic plan when it changes."""
        # BEGIN TODO 7
        road = self.road
        if self.target is None:
            self.target = int(road.lane_index(d))
        if self.plan is not None or self.cooldown > 0.0:        # one lane change at a time, with a pause between
            return
        cur = self.target
        new = None
        if self.blocked_ahead(float(road.lane_d(cur)), s, v, acts):
            # slower car in front: take the first neighbour lane that is safe and not itself blocked (left first)
            for lane in (cur + 1, cur - 1):
                if (0 <= lane < road.lanes and self.lane_is_safe(lane, s, d, v, acts)
                        and not self.blocked_ahead(float(road.lane_d(lane)), s, v, acts)):
                    new = lane
                    break
        elif cur > 0 and self.lane_is_safe(cur - 1, s, d, v, acts):
            # nothing blocks us: return to the right lane if it is free for a good distance
            lead = self.lead_gap(float(road.lane_d(cur - 1)), s, acts)
            if lead is None or lead[0] > 40.0:
                new = cur - 1
        if new is None:
            return
        d1 = float(road.lane_d(new))
        T = max(self.t_lc, min_duration(d1 - d))                # respect lateral accel / jerk limits
        e_psi = float(obs["frenet"][2])                         # heading error -> initial lateral speed v sin(e_psi)
        plan = quintic_lane_change(road, s, d, v * math.sin(e_psi), d1, max(v, 1.0), T)
        plan["t0"] = float(obs["t"])
        self.plan, self.target = plan, new
        # END TODO 7

    def __call__(self, obs):
        # BEGIN TODO 7
        road, dt = self.road, 0.05
        x, y, yaw, v = (float(q) for q in obs["ego"][:4])
        s, d, _ = (float(q) for q in obs["frenet"])
        t = float(obs["t"])
        acts = self.perceive(obs)
        self.cooldown = max(0.0, self.cooldown - dt)
        if self.plan is not None and t - self.plan["t0"] >= self.plan["t"][-1]:
            self.plan = None                                    # lane change done
            self.cooldown = 3.0
        self._decide(obs, s, d, v, acts)
        lane_d = float(road.lane_d(self.target))
        # Stanley on the planned d: sample the reference over the next metres (time = distance / speed)
        ss = s + np.arange(-10.0, 30.0, 0.5)
        tt = t + (ss - s) / max(v, 1.0)
        d_ref = np.array([self._d_ref(ti, lane_d) for ti in tt])
        px, py, _ = road.to_xy(ss, d_ref)
        pxy = np.stack([px, py], axis=1)
        dxy = np.gradient(pxy, axis=0)
        pyaw = np.arctan2(dxy[:, 1], dxy[:, 0])                 # heading of the planned path (includes the lateral slope)
        steer = stanley((x, y, yaw), max(v, 0.0), pxy, pyaw, k=self.k_lat, k_soft=self.k_soft)
        kappa_r = float(road.curvature_at(s))
        steer += math.atan(WHEELBASE * kappa_r / (1.0 - kappa_r * self._d_ref(t, lane_d)))   # curvature feed-forward
        steer = float(np.clip(steer, -MAX_STEER, MAX_STEER))
        # speed: ACC / curve limit / jerk limit, looking at the lane we are in and the one we go to
        lanes = {int(road.lane_index(d)), int(self.target)}
        self.accel = float(self.speed_command(s, d, v, [float(road.lane_d(i)) for i in lanes], acts, self.accel, dt))
        return steer, self.accel, {"plan": pxy}
        # END TODO 7


# ============================================================================ Bonus · MPC and safety filter
def mpc_step(e_y: float, e_psi: float, v, kappa, steer_prev: float = 0.0, ref=0.0, horizon: int = 15, dt: float = 0.1,
             q_y: float = 2.0, q_psi: float = 0.5, r: float = 0.5, r_rate: float = 2.0, wheelbase: float = WHEELBASE,
             max_steer: float = MAX_STEER, max_rate: float = 1.2, iters: int = 60, warm=None):
    """Lateral MPC on ``e_y += v dt e_psi``, ``e_psi += (v dt / L) u - v kappa dt`` (same signature as ``avsim.stubs``).

    The predicted errors are linear in ``u``, so the cost is a quadratic ``0.5 u^T H u + g^T u + c``. Solve it by
    projected gradient (step ``1 / lambda_max(H)``), projecting after every step onto ``|u| <= max_steer`` and the
    rate limit (clip each ``u[k]`` to ``u[k-1] +- max_rate dt`` in order).

    Returns:
        ``(steer, info)`` with ``info = {"u": (N,), "e_y": (N+1,), "e_psi": (N+1,), "cost": float}``.
    """
    # BEGIN BONUS
    N = int(horizon)
    v = np.broadcast_to(np.asarray(v, dtype=float), (N,)).astype(float)
    kappa = np.broadcast_to(np.asarray(kappa, dtype=float), (N,)).astype(float)
    ref = np.broadcast_to(np.asarray(ref, dtype=float), (N,)).astype(float)
    a = v * dt / wheelbase                                  # e_psi gain of u[j]
    # e_psi[k+1] = e_psi0 + sum_{j<=k} (a_j u_j - v_j kappa_j dt) = bp + Mp u ;  e_y[k+1] = e_y0 + sum_{j<=k} v_j dt e_psi[j]
    tri = np.tril(np.ones((N, N)))                          # cumulative sum over j <= k
    Mp = tri * a[None, :]
    bp = e_psi - tri @ (v * kappa * dt)                     # free response of e_psi[1..N]
    S = tri * (v * dt)[None, :]                             # e_y[k+1] depends on e_psi[0..k]
    epsi0 = np.r_[e_psi, bp[:-1]]                           # e_psi[0..N-1] free part
    Mp0 = np.vstack([np.zeros((1, N)), Mp[:-1]])            # e_psi[0..N-1] input part
    by = e_y + S @ epsi0
    My = S @ Mp0
    D = np.eye(N) - np.eye(N, k=-1)                         # (D u)[k] = u[k] - u[k-1]
    s0 = float(np.clip(steer_prev, -max_steer, max_steer))
    e0 = np.zeros(N)
    e0[0] = s0                                              # D u - e0 = rate residual with u[-1] = steer_prev
    H = 2.0 * (q_y * My.T @ My + q_psi * Mp.T @ Mp + r * np.eye(N) + r_rate * D.T @ D)
    g = 2.0 * (q_y * My.T @ (by - ref) + q_psi * Mp.T @ bp - r_rate * D.T @ e0)
    step = 1.0 / float(np.linalg.eigvalsh(H)[-1])           # 1 / lambda_max(H): safe gradient step

    def project(u):                                         # rate limit in order, then |u| <= max_steer
        out, prev = np.empty(N), s0
        for k in range(N):
            prev = float(np.clip(np.clip(u[k], prev - max_rate * dt, prev + max_rate * dt), -max_steer, max_steer))
            out[k] = prev
        return out

    u = np.zeros(N) if warm is None or np.size(warm) != N else np.asarray(warm, dtype=float).copy()
    u = project(u)
    for _ in range(int(iters)):
        u = project(u - step * (H @ u + g))
    epsi_pred = np.r_[e_psi, bp + Mp @ u]                   # forward prediction with the final u
    ey_pred = np.r_[e_y, by + My @ u]
    du = np.diff(np.r_[s0, u])
    cost = float(q_y * np.sum((ey_pred[1:] - ref) ** 2) + q_psi * np.sum(epsi_pred[1:] ** 2)
                 + r * np.sum(u ** 2) + r_rate * np.sum(du ** 2))
    return float(u[0]), {"u": u, "e_y": ey_pred, "e_psi": epsi_pred, "cost": cost}
    # END BONUS


def safety_filter(steer: float, accel: float, v: float, gap=None, v_lead: float = 0.0, a_lat_max: float = 3.0,
                  ttc_min: float = 3.0, d0: float = 5.0, a_brake: float = -6.0, wheelbase: float = WHEELBASE):
    """Last layer before the actuators: change the command only when it is unsafe.

    1. Lateral: the bicycle at speed ``v`` and steering ``delta`` has ``a_lat = v^2 tan(delta) / L``; clamp
       ``|delta| <= atan(a_lat_max L / v^2)``.
    2. Longitudinal: with a car ahead (``gap`` m, closing speed ``v - v_lead > 0``) and time to collision
       ``gap / (v - v_lead) < ttc_min``, command at most the deceleration that stops the closing before
       ``d0``: ``-(v - v_lead)^2 / (2 max(gap - d0, 0.5))`` (and never weaker than the planner's command).

    Returns:
        ``(steer, accel, info)`` with ``info = {"lat_clamped": bool, "ttc": float, "brake": bool}``.
    """
    # BEGIN BONUS
    # 1. lateral: a_lat = v^2 tan(delta) / L <= a_lat_max  <=>  |delta| <= atan(a_lat_max L / v^2)
    lim = math.atan(a_lat_max * wheelbase / max(v * v, 1e-6))
    lat_clamped = abs(steer) > lim
    if lat_clamped:
        steer = math.copysign(lim, steer)
    # 2. longitudinal: brake only when a car is ahead, closing, and TTC is below the threshold
    ttc, brake = math.inf, False
    if gap is not None and v - v_lead > 1e-9:
        closing = v - v_lead
        ttc = gap / closing
        if ttc < ttc_min:
            a_stop = -closing ** 2 / (2.0 * max(gap - d0, 0.5))   # stops the closing before d0
            a_stop = max(a_stop, a_brake)                          # actuator limit
            if a_stop < accel:                                     # never weaker than the planner's command
                accel, brake = a_stop, True
    return steer, accel, {"lat_clamped": bool(lat_clamped), "ttc": float(ttc), "brake": brake}
    # END BONUS
