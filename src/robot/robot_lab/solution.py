"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.
Grids are indexed ``occ[i, j]`` with ``i`` along x and ``j`` along y (see ``world.GridSpec``).

TODO 1  fk_2link, ik_2link                 arm kinematics (2 revolute joints)
TODO 2  inflate_grid, scan_to_grid         occupancy grid from a LiDAR scan
TODO 3  astar                              grid planner, 8-connected
TODO 4  rrt_star                           sampling planner
TODO 5  shortcut, path_curvature           smoothing and the curvature it leaves
TODO 6  pure_pursuit                       steering law for a unicycle
TODO 7  navigate                           closed loop: follow a path until goal / contact / timeout
Bonus   navigate_replan                    plan on your own LiDAR map and replan while driving
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .world import (DT, ROBOT_RADIUS, V_MAX, W_MAX, GridSpec, grid_segment_free, lidar_scan, resample,
                    unicycle_step, wrap)

__all__ = ["fk_2link", "ik_2link", "inflate_grid", "scan_to_grid", "astar", "rrt_star", "shortcut",
           "path_curvature", "pure_pursuit", "navigate", "navigate_replan"]


# ============================================================================ TODO 1 · arm kinematics
def fk_2link(q, l1: float = 0.4, l2: float = 0.3) -> np.ndarray:
    """Forward kinematics of a planar arm with two revolute joints, base at the origin.

    Args:
        q: Joint angles ``(q1, q2)``; ``q2`` is measured relative to link 1.
        l1, l2: Link lengths (m).

    Returns:
        End-effector position ``array([x, y])``.
    """
    # BEGIN TODO 1
    q1, q2 = float(q[0]), float(q[1])
    return np.array([
        l1 * math.cos(q1) + l2 * math.cos(q1 + q2),
        l1 * math.sin(q1) + l2 * math.sin(q1 + q2),
    ], dtype=float)
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    x, y, l1, l2 = float(x), float(y), float(l1), float(l2)
    r = math.hypot(x, y)
    if r > l1 + l2 + 1e-9 or r < abs(l1 - l2) - 1e-9:
        return None
    c2 = (x * x + y * y - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    c2 = max(-1.0, min(1.0, c2))
    q2 = -math.acos(c2) if elbow_up else math.acos(c2)
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    q1 = float(wrap(q1))
    if q2 < -math.pi or q2 > math.pi:
        q2 = float(wrap(q2))
    return np.array([q1, float(q2)], dtype=float)
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    g = np.asarray(occ, dtype=bool)
    out = g.copy()
    if radius <= 0.0:
        return out
    r_f = float(radius) / float(res)
    r_cells = int(math.floor(r_f + 1e-9))
    r2 = r_f * r_f + 1e-9
    nx, ny = g.shape
    for di in range(-r_cells, r_cells + 1):
        for dj in range(-r_cells, r_cells + 1):
            if di * di + dj * dj > r2 or (di == 0 and dj == 0):
                continue
            src = g[max(0, -di):nx - max(0, di), max(0, -dj):ny - max(0, dj)]
            out[max(0, di):nx - max(0, -di), max(0, dj):ny - max(0, -dj)] |= src
    return out
    # END TODO 2


def scan_to_grid(ranges, angles, pose, spec: GridSpec, max_range: float = 6.0, inflate: float = 0.0, occ=None):
    """Mark the end point of every beam that hit something (``range < max_range``) as occupied, then inflate.

    Args:
        ranges, angles: From ``world.lidar_scan`` (angles relative to the robot heading).
        pose: Robot pose ``(x, y, yaw)`` at the time of the scan.
        spec: Grid geometry; end points outside the grid are ignored.
        inflate: Inflation radius (m) applied with ``inflate_grid``.
        occ: Optional existing grid (hits before inflation) to add to; it is not modified.

    Returns:
        ``(hits, occ_inflated)``: the raw hit grid (use it as ``occ`` for the next scan) and the inflated grid.
    """
    # BEGIN TODO 2
    hits = np.zeros(spec.shape, dtype=bool) if occ is None else np.asarray(occ, dtype=bool).copy()
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    r = np.asarray(ranges, dtype=float)
    a = np.asarray(angles, dtype=float)
    mask = r < float(max_range)
    if np.any(mask):
        ex = x + r[mask] * np.cos(yaw + a[mask])
        ey = y + r[mask] * np.sin(yaw + a[mask])
        ii = np.floor((ex - spec.x0) / spec.res).astype(int)
        jj = np.floor((ey - spec.y0) / spec.res).astype(int)
        ok = (ii >= 0) & (ii < spec.nx) & (jj >= 0) & (jj < spec.ny)
        hits[ii[ok], jj[ok]] = True
    return hits, inflate_grid(hits, spec.res, inflate)
    # END TODO 2


# ============================================================================ TODO 3 · A*
def astar(occ, start, goal):
    """A* on an 8-connected grid.

    Moves cost 1 (straight) or sqrt(2) (diagonal); a diagonal move is allowed only if both side cells are free
    (no corner cutting). Use an admissible heuristic (octile or Euclidean distance).

    Args:
        occ: Bool grid, ``True`` = blocked.
        start, goal: Cells ``(i, j)``.

    Returns:
        ``(path, n_expanded)``: list of cells from start to goal inclusive (``None`` if no path or if start/goal
        is blocked or outside the grid) and the number of cells popped from the open list.
    """
    # BEGIN TODO 3
    g = np.asarray(occ, dtype=bool)
    nx, ny = g.shape
    s = (int(start[0]), int(start[1]))
    t = (int(goal[0]), int(goal[1]))
    if not (0 <= s[0] < nx and 0 <= s[1] < ny and 0 <= t[0] < nx and 0 <= t[1] < ny):
        return None, 0
    if g[s] or g[t]:
        return None, 0
    if s == t:
        return [s], 1

    sq2 = math.sqrt(2.0)
    d_sq2 = sq2 - 1.0

    def h(cell):
        dx = abs(cell[0] - t[0])
        dy = abs(cell[1] - t[1])
        return (dx if dx > dy else dy) + d_sq2 * (dy if dx > dy else dx)

    g_score = {s: 0.0}
    came_from = {}
    pq = [(h(s), 0.0, s)]
    moves = (
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, sq2), (-1, 1, sq2), (1, -1, sq2), (1, 1, sq2),
    )
    n_expanded = 0
    while pq:
        _, cost, cur = heapq.heappop(pq)
        if cost > g_score.get(cur, math.inf) + 1e-12:
            continue
        n_expanded += 1
        if cur == t:
            path = [cur]
            while cur in came_from:
                cur = came_from[cur]
                path.append(cur)
            path.reverse()
            return path, n_expanded
        ci, cj = cur
        for di, dj, sc in moves:
            ni, nj = ci + di, cj + dj
            if not (0 <= ni < nx and 0 <= nj < ny) or g[ni, nj]:
                continue
            if di != 0 and dj != 0 and (g[ci, nj] or g[ni, cj]):
                continue
            nxt = (ni, nj)
            nc = cost + sc
            if nc < g_score.get(nxt, math.inf) - 1e-12:
                g_score[nxt] = nc
                came_from[nxt] = cur
                heapq.heappush(pq, (nc + h(nxt), nc, nxt))
    return None, n_expanded
    # END TODO 3


# ============================================================================ TODO 4 · RRT*
def rrt_star(is_free, start, goal, bounds, rng, n_iter: int = 1500, step: float = 0.5, radius: float = 1.0,
             goal_bias: float = 0.1, goal_tol: float = 0.3):
    """RRT* in the plane.

    Each iteration: sample a point (the goal with probability ``goal_bias``, else uniform in ``bounds``), steer
    from the nearest node at most ``step`` m towards it, and if ``is_free(nearest, new)``:
    choose the parent among the nodes within ``radius`` that gives the lowest cost-to-come through a free segment,
    then rewire those neighbours through the new node when that lowers their cost.
    Keep iterating after the goal is first reached (that is what makes it RRT*, not RRT).

    Args:
        is_free: ``is_free(a, b) -> bool`` for the straight segment ``a -> b``.
        start, goal: ``(x, y)``.
        bounds: ``(xmin, ymin, xmax, ymax)``.
        rng: ``np.random.Generator`` (use only this for randomness).
        goal_tol: A node within this distance of the goal with a free segment to it can finish the path.

    Returns:
        ``(path, info)``: ``path`` is an ``(N, 2)`` array from start to exactly ``goal`` (``None`` if not found);
        ``info = {"n_nodes": int, "cost": float (path length, inf if none), "first_iter": int or None}``
        where ``first_iter`` is the iteration at which the goal was first reached.
    """
    # BEGIN TODO 4
    xmin, ymin, xmax, ymax = (float(q) for q in bounds)
    start_pt = np.asarray(start, dtype=float)[:2]
    goal_pt = np.asarray(goal, dtype=float)[:2]

    max_nodes = int(n_iter) + 2
    pts = np.empty((max_nodes, 2), dtype=float)
    parents = np.full(max_nodes, -1, dtype=int)
    costs = np.zeros(max_nodes, dtype=float)
    children = [[] for _ in range(max_nodes)]
    pts[0] = start_pt
    n_nodes = 1
    goal_cands = []
    first_iter = None
    r2 = float(radius) ** 2

    if float(np.linalg.norm(start_pt - goal_pt)) <= goal_tol and is_free(start_pt, goal_pt):
        goal_cands.append(0)
        first_iter = 0

    for it in range(int(n_iter)):
        if rng.random() < goal_bias:
            sample = goal_pt
        else:
            sample = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)], dtype=float)

        diff = pts[:n_nodes] - sample
        d2 = diff[:, 0] ** 2 + diff[:, 1] ** 2
        near_idx = int(np.argmin(d2))
        d_near = math.sqrt(float(d2[near_idx]))
        if d_near < 1e-9:
            continue
        if d_near > step:
            new_pt = pts[near_idx] + (sample - pts[near_idx]) * (step / d_near)
            d_step = float(step)
        else:
            new_pt = sample.copy()
            d_step = d_near

        if not is_free(pts[near_idx], new_pt):
            continue

        ndiff = pts[:n_nodes] - new_pt
        nd2 = ndiff[:, 0] ** 2 + ndiff[:, 1] ** 2
        nbrs = np.flatnonzero(nd2 <= r2)

        best_p = near_idx
        best_c = float(costs[near_idx]) + d_step
        nbr_dists = {}
        for j in nbrs:
            j = int(j)
            dj = math.sqrt(float(nd2[j]))
            nbr_dists[j] = dj
            cand_c = float(costs[j]) + dj
            if cand_c < best_c - 1e-12 and is_free(pts[j], new_pt):
                best_p = j
                best_c = cand_c

        new_idx = n_nodes
        pts[new_idx] = new_pt
        parents[new_idx] = best_p
        costs[new_idx] = best_c
        children[best_p].append(new_idx)
        n_nodes += 1

        for j, dj in nbr_dists.items():
            if j == best_p:
                continue
            new_cj = best_c + dj
            if new_cj < float(costs[j]) - 1e-12 and is_free(new_pt, pts[j]):
                old_p = int(parents[j])
                if old_p >= 0:
                    children[old_p].remove(j)
                parents[j] = new_idx
                children[new_idx].append(j)
                delta = new_cj - float(costs[j])
                stack = [j]
                while stack:
                    u = stack.pop()
                    costs[u] += delta
                    stack.extend(children[u])

        if float(np.linalg.norm(new_pt - goal_pt)) <= goal_tol and is_free(new_pt, goal_pt):
            goal_cands.append(new_idx)
            if first_iter is None:
                first_iter = it

    if not goal_cands:
        return None, {"n_nodes": int(n_nodes), "cost": math.inf, "first_iter": None}

    best_g = min(goal_cands, key=lambda idx: float(costs[idx]) + float(np.linalg.norm(pts[idx] - goal_pt)))
    chain = []
    cur = int(best_g)
    while cur >= 0:
        chain.append(pts[cur])
        cur = int(parents[cur])
    chain.reverse()
    if float(np.linalg.norm(chain[-1] - goal_pt)) > 1e-9:
        chain.append(goal_pt)
    else:
        chain[-1] = goal_pt
    path = np.asarray(chain, dtype=float)
    total_cost = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))
    return path, {"n_nodes": int(n_nodes), "cost": total_cost, "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    pts = np.asarray(path, dtype=float).copy()
    if len(pts) <= 2:
        return pts
    for _ in range(int(n_iter)):
        n = len(pts)
        if n <= 2:
            break
        i = int(rng.integers(0, n - 2))
        j = int(rng.integers(i + 2, n))
        if is_free(pts[i], pts[j]):
            pts = np.vstack([pts[:i + 1], pts[j:]])
    return pts
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = resample(path, spacing)
    if len(p) < 3:
        return np.zeros(0, dtype=float)
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab = b - a
    bc = c - b
    ca = a - c
    cross = ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0]
    denom = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ca, axis=1)
    return np.where(denom > 1e-12, 2.0 * cross / np.maximum(denom, 1e-12), 0.0)
    # END TODO 5


# ============================================================================ TODO 6 · pure pursuit
def pure_pursuit(pose, path, idx: int, lookahead: float, v_ref: float = 0.6, w_max: float = W_MAX):
    """Pure pursuit for a unicycle.

    1. Move ``idx`` forward (never backward) to the path point closest to the robot, searching only a short
       window ahead (at most ``2 * lookahead`` m of path) so a path that comes back near itself is not skipped.
    2. Target = first path point at least ``lookahead`` m from the robot, searching forward from ``idx``;
       if none is that far, the last point.
    3. ``alpha`` = bearing of the target in the robot frame. If ``|alpha| > pi/2`` turn in place:
       ``v = 0, w = w_max * sign(alpha)``. Otherwise ``w = 2 v_ref sin(alpha) / L`` with ``L`` the distance to the
       target; if ``|w| > w_max`` clip it and lower ``v`` so the turning radius stays the same.

    Args:
        pose: ``(x, y, yaw)``.
        path: ``(N, 2)`` points, densely spaced (use ``world.resample``).

    Returns:
        ``(v, w, idx, target)``.
    """
    # BEGIN TODO 6
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    p = np.asarray(path, dtype=float)
    n = len(p)
    idx = max(0, min(int(idx), n - 1))

    # 1. Advance idx within 2 * lookahead arc-length window
    s_acc = 0.0
    end = idx
    max_s = 2.0 * float(lookahead)
    while end + 1 < n:
        seg = math.hypot(float(p[end + 1, 0] - p[end, 0]), float(p[end + 1, 1] - p[end, 1]))
        if s_acc + seg > max_s:
            break
        s_acc += seg
        end += 1
    win = p[idx:end + 1]
    d2 = (win[:, 0] - x) ** 2 + (win[:, 1] - y) ** 2
    idx = idx + int(np.argmin(d2))

    # 2. First point from idx at least lookahead away
    la2 = float(lookahead) ** 2
    tgt_idx = n - 1
    for j in range(idx, n):
        dx_j = float(p[j, 0]) - x
        dy_j = float(p[j, 1]) - y
        if dx_j * dx_j + dy_j * dy_j >= la2:
            tgt_idx = j
            break
    target = p[tgt_idx]

    # 3. Steering law
    dx, dy = float(target[0]) - x, float(target[1]) - y
    L = math.hypot(dx, dy)
    if L < 1e-9:
        return 0.0, 0.0, int(idx), target
    alpha = float(wrap(math.atan2(dy, dx) - yaw))
    if abs(alpha) > math.pi / 2.0:
        v = 0.0
        w = float(w_max) if alpha >= 0.0 else -float(w_max)
    else:
        v = float(v_ref)
        w = 2.0 * v * math.sin(alpha) / L
        if abs(w) > float(w_max):
            scale = float(w_max) / abs(w)
            w = math.copysign(float(w_max), w)
            v *= scale
    return float(v), float(w), int(idx), target
    # END TODO 6


# ============================================================================ TODO 7 · closed loop
def navigate(world, path, lookahead: float = 0.6, v_ref: float = 0.6, max_time: float = 60.0, goal_tol: float = 0.15,
             start_pose=None):
    """Follow ``path`` with ``pure_pursuit`` on the simulated robot until one of:

    * ``"goal"``: the robot centre is within ``goal_tol`` of the last path point,
    * ``"collision"``: ``world.collides(xy)`` after a step (stop there),
    * ``"timeout"``: ``max_time`` seconds elapsed.

    Steps: resample the path every 0.05 m; state ``[x, y, yaw, v, w]`` starts at ``start_pose`` (default
    ``world.start``) at rest; each step call ``pure_pursuit`` then ``unicycle_step`` from ``world.py`` (time step ``DT``).
    Within ``lookahead`` of the goal, scale ``v_ref`` by ``distance / lookahead`` (but at least 0.1 m/s) so the
    robot does not overshoot.

    Returns:
        ``{"status": str, "time": float, "traj": (T+1, 5) array of states including the start}``.
    """
    # BEGIN TODO 7
    p = resample(path, 0.05)
    sp = world.start if start_pose is None else start_pose
    state = np.array([float(sp[0]), float(sp[1]), float(sp[2]), 0.0, 0.0], dtype=float)
    traj = [state.copy()]
    idx = 0
    goal = p[-1]
    n_steps = int(round(float(max_time) / DT))
    status = "timeout"

    for _ in range(n_steps):
        dist_goal = float(np.linalg.norm(state[:2] - goal))
        if dist_goal <= goal_tol:
            status = "goal"
            break
        v_cur = float(v_ref)
        if dist_goal < float(lookahead):
            v_cur = max(0.1, float(v_ref) * dist_goal / float(lookahead))
        v_cmd, w_cmd, idx, _ = pure_pursuit(state[:3], p, idx, lookahead, v_ref=v_cur)
        state = unicycle_step(state, v_cmd, w_cmd, DT)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
        if float(np.linalg.norm(state[:2] - goal)) <= goal_tol:
            status = "goal"
            break

    traj_arr = np.asarray(traj, dtype=float)
    return {"status": status, "time": float((len(traj_arr) - 1) * DT), "traj": traj_arr}
    # END TODO 7


# ============================================================================ Bonus · plan on your own map
def navigate_replan(world, lookahead: float = 0.6, v_ref: float = 0.6, res: float = 0.05,
                    inflate: float = ROBOT_RADIUS + 0.05, noise_std: float = 0.0, replan_every: float = 1.0,
                    max_time: float = 90.0, goal_tol: float = 0.15, seed: int = 0, n_beams: int = 180):
    """Drive from ``world.start`` to ``world.goal`` WITHOUT the prior map: the robot starts with an empty grid
    (unknown = free), scans with ``lidar_scan(world, pose, n_beams, noise_std=noise_std, rng=...)``, adds the hits
    with your ``scan_to_grid``, plans with your ``astar`` on the inflated grid and follows with ``pure_pursuit``.
    Every ``replan_every`` seconds it scans again and replans from where it is. If the robot's own cell or the goal
    cell becomes blocked in the inflated grid, clear a disc of ``inflate`` around it before planning.

    Returns:
        ``{"status": "goal"|"collision"|"timeout"|"no_path", "time", "traj", "n_replans", "map_hits": int}``.
    """
    # BEGIN BONUS
    raise NotImplementedError("bonus chưa làm")
    # END BONUS
