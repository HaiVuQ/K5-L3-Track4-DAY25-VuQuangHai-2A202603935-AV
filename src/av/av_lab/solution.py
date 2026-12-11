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
    x, y, yaw, v = (float(q) for q in state)
    lr = wheelbase / 2.0
    beta = math.atan((lr / wheelbase) * math.tan(float(steer)))
    nx = x + v * math.cos(yaw + beta) * dt
    ny = y + v * math.sin(yaw + beta) * dt
    nyaw = yaw + (v / lr) * math.sin(beta) * dt
    nv = max(0.0, v + float(accel) * dt)
    return np.array([nx, ny, nyaw, nv], dtype=float)
    # END TODO 1


def turning_radius(steer: float, wheelbase: float = WHEELBASE) -> float:
    """Radius (m) of the circle driven by the rear axle at a constant steering angle: ``L / tan(steer)``.

    Returns ``inf`` for ``steer == 0``; the sign follows the steering (positive = left).
    """
    # BEGIN TODO 1
    t = math.tan(float(steer))
    if abs(t) < 1e-12:
        return math.inf
    return float(wheelbase / t)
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
    g = np.asarray(blocked, bool)
    H, W = g.shape
    sr, sc = int(start[0]), int(start[1])
    gr, gc = int(goal[0]), int(goal[1])
    if not (0 <= sr < H and 0 <= sc < W and 0 <= gr < H and 0 <= gc < W):
        return None
    if g[sr, sc] or g[gr, gc]:
        return None
    if (sr, sc) == (gr, gc):
        return [(sr, sc)]

    start_t, goal_t = (sr, sc), (gr, gc)
    g_score = {start_t: 0.0}
    came_from = {}
    pq = [(math.hypot(gr - sr, gc - sc), 0.0, start_t)]
    moves = [
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, math.sqrt(2.0)), (-1, 1, math.sqrt(2.0)),
        (1, -1, math.sqrt(2.0)), (1, 1, math.sqrt(2.0)),
    ]
    while pq:
        _, cost, cur = heapq.heappop(pq)
        if cur == goal_t:
            path = [cur]
            while cur in came_from:
                cur = came_from[cur]
                path.append(cur)
            path.reverse()
            return path
        if cost > g_score.get(cur, math.inf) + 1e-12:
            continue
        r, c = cur
        for dr, dc, step_cost in moves:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < H and 0 <= nc < W) or g[nr, nc]:
                continue
            if dr != 0 and dc != 0 and (g[r, nc] or g[nr, c]):
                continue
            nxt = (nr, nc)
            ncost = cost + step_cost
            if ncost < g_score.get(nxt, math.inf) - 1e-12:
                g_score[nxt] = ncost
                came_from[nxt] = cur
                heapq.heappush(pq, (ncost + math.hypot(gr - nr, gc - nc), ncost, nxt))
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
    gx, gy, gyaw = env.goal

    def pose_clear(x: float, y: float, heading: float) -> bool:
        if not (env.pose_free(x, y, heading) and env.point_free(x, y, 0.45)):
            return False
        if margin > 0.0:
            nx, ny = -math.sin(heading) * margin, math.cos(heading) * margin
            if not (env.pose_free(x + nx, y + ny, heading) and env.pose_free(x - nx, y - ny, heading)):
                return False
        return True

    def seg_clear(a, b) -> bool:
        dx, dy = float(b[0] - a[0]), float(b[1] - a[1])
        dist = math.hypot(dx, dy)
        if dist < 1e-6:
            return True
        heading = math.atan2(dy, dx)
        n = max(1, int(math.ceil(dist / 0.25)))
        for q in range(n + 1):
            u = q / n
            if not pose_clear(float(a[0]) + dx * u, float(a[1]) + dy * u, heading):
                return False
        return True

    approach = None
    for dist_app in (5.0, 4.5, 4.0, 3.5, 3.0):
        ax, ay = gx - dist_app * math.cos(gyaw), gy - dist_app * math.sin(gyaw)
        if seg_clear((ax, ay), (gx, gy)):
            approach = (ax, ay)
            break

    start_cell = env.cell_of(env.start[0], env.start[1])
    target_cell = env.cell_of(approach[0], approach[1]) if approach is not None else env.cell_of(gx, gy)
    cell_path = None
    for r_inf in range(margin_cells + 1, -1, -1):
        inf_grid = inflate(env.grid, r_inf) if r_inf > 0 else env.grid.copy()
        inf_grid[start_cell] = False
        inf_grid[target_cell] = False
        cell_path = astar(inf_grid, start_cell, target_cell)
        if cell_path is not None:
            break
    if cell_path is None:
        return None

    pts = np.array([[(c + 0.5) * env.cell, (r + 0.5) * env.cell] for r, c in cell_path], dtype=float)
    pts[0] = [env.start[0], env.start[1]]
    pts[-1] = list(approach) if approach is not None else [gx, gy]

    short = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        best_j = i + 1
        for j in range(len(pts) - 1, i + 1, -1):
            if seg_clear(pts[i], pts[j]):
                best_j = j
                break
        short.append(pts[best_j])
        i = best_j

    if approach is not None:
        short.append(np.array([gx, gy], dtype=float))

    arc_free = lambda x, y, h: env.pose_free(x, y, h) and env.point_free(x, y, 0.45)
    smooth = fillet(short, radius, arc_free)
    return resample(smooth, spacing)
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
    c0, c1, c2 = float(d0), float(d_dot0), 0.0
    T = float(T)
    A = np.array([
        [T ** 3, T ** 4, T ** 5],
        [3.0 * T ** 2, 4.0 * T ** 3, 5.0 * T ** 4],
        [6.0 * T, 12.0 * T ** 2, 20.0 * T ** 3],
    ], dtype=float)
    b = np.array([float(d1) - c0 - c1 * T, -c1, 0.0], dtype=float)
    c3, c4, c5 = np.linalg.solve(A, b)
    coeffs = np.array([c0, c1, c2, c3, c4, c5], dtype=float)

    n = max(1, int(round(T / dt)))
    t = np.linspace(0.0, T, n + 1)
    s = float(s0) + float(v) * t
    d = c0 + c1 * t + c2 * (t ** 2) + c3 * (t ** 3) + c4 * (t ** 4) + c5 * (t ** 5)
    x, y, _ = road.to_xy(s, d)
    xy = np.stack([x, y], axis=1)
    d_ddd = 6.0 * c3 + 24.0 * c4 * t + 60.0 * c5 * (t ** 2)
    dt_eff = float(t[1] - t[0]) if len(t) > 1 else float(dt)
    jerk_cost = float(np.sum(d_ddd ** 2) * dt_eff)
    return {"t": t, "s": s, "d": d, "xy": xy, "jerk_cost": jerk_cost, "coeffs": coeffs}
    # END TODO 3


def min_duration(D: float, a_lat_max: float = 2.0, j_lat_max: float = 4.0) -> float:
    """Shortest ``T`` (s) for a rest-to-rest quintic of lateral size ``|D|`` (m) that respects both limits.

    For that quintic the peak lateral acceleration is ``10 / sqrt(3) * D / T^2`` and the peak jerk is
    ``60 * D / T^3`` (derive them: maxima of ``d''`` and ``d'''``).
    """
    # BEGIN TODO 3
    D_abs = abs(float(D))
    if D_abs == 0.0:
        return 0.0
    t_a = math.sqrt((10.0 / math.sqrt(3.0)) * D_abs / float(a_lat_max))
    t_j = (60.0 * D_abs / float(j_lat_max)) ** (1.0 / 3.0)
    return float(max(t_a, t_j))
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
    integral, prev_err = state
    err = float(err)
    integral = max(-i_limit, min(i_limit, float(integral) + err * float(dt)))
    deriv = 0.0 if prev_err is None else (err - float(prev_err)) / float(dt)
    u = float(kp) * err + float(ki) * integral + float(kd) * deriv
    u = max(-limit, min(limit, u))
    return float(u), (float(integral), err)
    # END TODO 4


# ============================================================================ TODO 5 · steering laws
def pure_pursuit(pose, target, wheelbase: float = WHEELBASE) -> float:
    """Steering (rad) that puts a bicycle at ``pose = (x, y, yaw)`` on a circle through ``target = (x, y)``.

    With ``(lx, ly)`` the target in the car frame and ``l^2 = lx^2 + ly^2``: ``atan2(2 L ly, l^2)`` (0 if ``l^2 < 1e-6``).
    """
    # BEGIN TODO 5
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    dx = float(target[0]) - x
    dy = float(target[1]) - y
    l2 = dx * dx + dy * dy
    if l2 < 1e-6:
        return 0.0
    ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
    return float(math.atan2(2.0 * float(wheelbase) * ly, l2))
    # END TODO 5


def stanley(pose, v: float, path_xy, path_yaw, k: float = 1.2, k_soft: float = 1.0, wheelbase: float = WHEELBASE) -> float:
    """Stanley steering (rad) measured at the front axle (``pose`` is the car centre, front = centre + L/2).

    Nearest path point ``p`` to the front axle; cross-track error ``e`` positive when the axle is LEFT of the path;
    return ``wrap(path_yaw[p] - yaw) + atan2(-k e, v + k_soft)``.
    """
    # BEGIN TODO 5
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    fx = x + 0.5 * float(wheelbase) * math.cos(yaw)
    fy = y + 0.5 * float(wheelbase) * math.sin(yaw)
    pts = np.asarray(path_xy, dtype=float)
    d2 = (pts[:, 0] - fx) ** 2 + (pts[:, 1] - fy) ** 2
    idx = int(np.argmin(d2))
    pyaw = float(path_yaw[idx])
    dx = fx - float(pts[idx, 0])
    dy = fy - float(pts[idx, 1])
    e = -math.sin(pyaw) * dx + math.cos(pyaw) * dy
    return float(_wrap(pyaw - yaw) + math.atan2(-float(k) * e, float(v) + float(k_soft)))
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
        s, d, _ = (float(q) for q in obs["frenet"])
        if self.lane_d is None:
            self.lane_d = float(self.road.lane_d(self.road.lane_index(d)))
        x, y, yaw, v = (float(q) for q in obs["ego"][:4])

        if self.law == "pure_pursuit":
            ld = max(self.ld_min, self.ld_gain * v)
            tx, ty, _ = self.road.to_xy(s + ld, self.lane_d)
            steer = pure_pursuit((x, y, yaw), (float(tx), float(ty)))
        else:
            ss = np.arange(max(0.0, s - 2.0), s + 15.0, 0.25)
            px, py, pyaw = self.road.to_xy(ss, np.full_like(ss, self.lane_d))
            steer = stanley((x, y, yaw), v, np.stack([px, py], axis=1), pyaw, k=self.k)
            if self.ff:
                kap = float(self.road.curvature_at(s + 0.5 * WHEELBASE))
                steer += math.atan(WHEELBASE * kap)
        steer = float(np.clip(steer, -MAX_STEER, MAX_STEER))

        v_tgt = curve_speed(self.road, s, self.v_set)
        accel, self.pid = pid_step(self.pid, v_tgt - v, 0.05, self.kp_v, self.ki_v, limit=3.0, i_limit=10.0)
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
        if self.plan is not None:
            tau = float(t) - float(self.plan["t0"])
            T = float(self.plan["t"][-1])
            if 0.0 <= tau <= T:
                c = self.plan["coeffs"]
                return float(c[0] + c[1] * tau + c[2] * tau ** 2 + c[3] * tau ** 3 + c[4] * tau ** 4 + c[5] * tau ** 5)
        return float(lane_d)
        # END TODO 7

    def _decide(self, obs, s, d, v, acts):
        """Pick the target lane; start a quintic plan when it changes."""
        # BEGIN TODO 7
        t = float(obs["t"])
        if self.target is None:
            self.target = int(self.road.lane_index(d))
        if self.plan is not None and (t - float(self.plan["t0"])) >= float(self.plan["t"][-1]):
            self.plan = None
            self.cooldown = 1.5
        self.cooldown = max(0.0, self.cooldown - 0.05)

        if self.plan is None and self.cooldown <= 0.0:
            cur_d = float(self.road.lane_d(self.target))
            new_target = None
            if self.blocked_ahead(cur_d, s, v, acts):
                safe_cands = [
                    l for l in (self.target + 1, self.target - 1)
                    if 0 <= l < self.road.lanes and self.lane_is_safe(l, s, d, v, acts)
                ]
                clear_cands = [
                    l for l in safe_cands
                    if not self.blocked_ahead(float(self.road.lane_d(l)), s, v, acts)
                ]
                if clear_cands:
                    new_target = clear_cands[0]
                elif safe_cands:
                    new_target = safe_cands[0]
            elif self.target > 0:
                right = self.target - 1
                right_d = float(self.road.lane_d(right))
                lead_r = self.lead_gap(right_d, s, acts)
                right_clear = (lead_r is None or lead_r[0] > 70.0) and not self.blocked_ahead(right_d, s, v, acts)
                if right_clear and self.lane_is_safe(right, s, d, v, acts):
                    new_target = right

            if new_target is not None and new_target != self.target:
                d1 = float(self.road.lane_d(new_target))
                T = max(float(self.t_lc), min_duration(d1 - d))
                d_dot0 = float(v) * math.sin(float(obs["frenet"][2]))
                plan = quintic_lane_change(self.road, s, d, d_dot0, d1, max(float(v), 1.0), T)
                plan["t0"] = t
                self.plan = plan
                self.target = new_target
        # END TODO 7

    def __call__(self, obs):
        # BEGIN TODO 7
        t = float(obs["t"])
        x, y, yaw, v = (float(q) for q in obs["ego"][:4])
        s, d, _ = (float(q) for q in obs["frenet"])
        acts = self.perceive(obs)
        self._decide(obs, s, d, v, acts)

        target_d = float(self.road.lane_d(self.target))
        d_ref = self._d_ref(t, target_d)
        ss = np.arange(max(0.0, s - 2.0), s + 15.0, 0.25)
        v_eff = max(v, 1.0)
        if self.plan is not None:
            T = float(self.plan["t"][-1])
            tau_raw = (t - float(self.plan["t0"])) + (ss - s) / v_eff
            taus = np.clip(tau_raw, 0.0, T)
            c = self.plan["coeffs"]
            ds = c[0] + c[1] * taus + c[2] * taus ** 2 + c[3] * taus ** 3 + c[4] * taus ** 4 + c[5] * taus ** 5
            d_dot = c[1] + 2.0 * c[2] * taus + 3.0 * c[3] * taus ** 2 + 4.0 * c[4] * taus ** 3 + 5.0 * c[5] * taus ** 4
            d_dot = np.where((tau_raw >= 0.0) & (tau_raw <= T), d_dot, 0.0)
            px, py, ryaw = self.road.to_xy(ss, ds)
            pyaw = ryaw + np.arctan2(d_dot, v_eff)
        else:
            px, py, pyaw = self.road.to_xy(ss, np.full_like(ss, target_d))

        steer = stanley((x, y, yaw), v, np.stack([px, py], axis=1), pyaw, k=self.k_lat, k_soft=self.k_soft)
        kap = float(self.road.curvature_at(s + 0.5 * WHEELBASE))
        steer = float(np.clip(steer + math.atan(WHEELBASE * kap), -MAX_STEER, MAX_STEER))

        cur_lane_d = float(self.road.lane_d(self.road.lane_index(d)))
        lanes_d = [target_d] if abs(cur_lane_d - target_d) < 1e-3 else [cur_lane_d, target_d]
        self.accel = float(self.speed_command(s, d, v, lanes_d, acts, self.accel, dt=0.05))
        return steer, self.accel, {"target_lane": int(self.target), "d_ref": float(d_ref)}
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
    v_arr = np.broadcast_to(np.asarray(v, dtype=float), (N,))
    kap_arr = np.broadcast_to(np.asarray(kappa, dtype=float), (N,))
    ref_arr = np.broadcast_to(np.asarray(ref, dtype=float), (N,))

    # Build linear rollout matrices: e_y[1:] = f_y + S_y @ u, e_psi[1:] = f_psi + S_psi @ u
    S_y = np.zeros((N, N), dtype=float)
    S_psi = np.zeros((N, N), dtype=float)
    f_y = np.zeros(N, dtype=float)
    f_psi = np.zeros(N, dtype=float)

    cur_ey = float(e_y)
    cur_epsi = float(e_psi)
    row_ey = np.zeros(N, dtype=float)
    row_epsi = np.zeros(N, dtype=float)
    for k in range(N):
        vk_dt = float(v_arr[k]) * float(dt)
        next_ey = cur_ey + vk_dt * cur_epsi
        next_row_ey = row_ey + vk_dt * row_epsi

        next_epsi = cur_epsi - vk_dt * float(kap_arr[k])
        next_row_epsi = row_epsi.copy()
        next_row_epsi[k] += vk_dt / float(wheelbase)

        f_y[k], S_y[k] = next_ey, next_row_ey
        f_psi[k], S_psi[k] = next_epsi, next_row_epsi
        cur_ey, row_ey = next_ey, next_row_ey
        cur_epsi, row_epsi = next_epsi, next_row_epsi

    D = np.eye(N, dtype=float)
    for k in range(1, N):
        D[k, k - 1] = -1.0
    b0 = np.zeros(N, dtype=float)
    b0[0] = float(steer_prev)

    H = 2.0 * (q_y * (S_y.T @ S_y) + q_psi * (S_psi.T @ S_psi) + r * np.eye(N) + r_rate * (D.T @ D))
    g = 2.0 * (q_y * (S_y.T @ (f_y - ref_arr)) + q_psi * (S_psi.T @ f_psi) - r_rate * (D.T @ b0))

    lip = float(np.linalg.eigvalsh(H)[-1])
    step = 1.0 / max(lip, 1e-9)
    du_max = float(max_rate) * float(dt)

    def project(u_vec):
        prev = float(steer_prev)
        for k in range(N):
            uk = float(u_vec[k])
            uk = max(prev - du_max, min(prev + du_max, uk))
            uk = max(-max_steer, min(max_steer, uk))
            u_vec[k] = uk
            prev = uk
        return u_vec

    if warm is not None and len(warm) == N:
        u = np.asarray(warm, dtype=float).copy()
    else:
        u = np.full(N, float(steer_prev), dtype=float)
    project(u)

    for _ in range(int(iters)):
        u -= step * (H @ u + g)
        project(u)

    ey_pred = np.empty(N + 1, dtype=float)
    epsi_pred = np.empty(N + 1, dtype=float)
    ey_pred[0] = float(e_y)
    epsi_pred[0] = float(e_psi)
    ey_pred[1:] = f_y + S_y @ u
    epsi_pred[1:] = f_psi + S_psi @ u

    du = D @ u - b0
    cost = float(
        q_y * np.sum((ey_pred[1:] - ref_arr) ** 2)
        + q_psi * np.sum(epsi_pred[1:] ** 2)
        + r * np.sum(u ** 2)
        + r_rate * np.sum(du ** 2)
    )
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
    steer = float(steer)
    accel = float(accel)
    v = float(v)
    lat_clamped = False
    if v > 1e-3:
        delta_max = math.atan(float(a_lat_max) * float(wheelbase) / (v * v))
        if abs(steer) > delta_max:
            steer = math.copysign(delta_max, steer)
            lat_clamped = True

    brake = False
    ttc = math.inf
    if gap is not None:
        v_rel = v - float(v_lead)
        if v_rel > 1e-6:
            ttc = float(gap) / v_rel
            if ttc < float(ttc_min):
                a_req = -(v_rel * v_rel) / (2.0 * max(float(gap) - float(d0), 0.5))
                a_safe = max(float(a_brake), a_req)
                if a_safe < accel:
                    accel = a_safe
                    brake = True
    return steer, accel, {"lat_clamped": lat_clamped, "ttc": float(ttc), "brake": brake}
    # END BONUS
