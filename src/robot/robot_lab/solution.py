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
    q1, q2 = q
    return np.array([l1 * math.cos(q1) + l2 * math.cos(q1 + q2),
                     l1 * math.sin(q1) + l2 * math.sin(q1 + q2)])
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    cos_q2 = (x * x + y * y - l1 * l1 - l2 * l2) / (2 * l1 * l2)
    if not -1 - 1e-12 <= cos_q2 <= 1 + 1e-12:
        return None
    q2 = math.acos(max(-1.0, min(1.0, cos_q2)))
    if elbow_up:
        q2 = -q2
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array([wrap(q1), wrap(q2)])
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    grid = np.asarray(occ, dtype=bool)
    grown = grid.copy()
    nx, ny = grid.shape
    reach = max(0, math.floor(radius / res + 1e-12))
    for dx in range(-min(reach, nx - 1), min(reach, nx - 1) + 1):
        for dy in range(-min(reach, ny - 1), min(reach, ny - 1) + 1):
            if math.hypot(dx, dy) * res > radius + 1e-12:
                continue
            grown[max(0, dx):nx + min(0, dx), max(0, dy):ny + min(0, dy)] |= (
                grid[max(0, -dx):nx - max(0, dx), max(0, -dy):ny - max(0, dy)])
    return grown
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
    ranges, angles = np.asarray(ranges), np.asarray(angles)
    hit = np.isfinite(ranges) & (ranges >= 0.0) & (ranges < max_range)
    x, y, yaw = pose
    heading = yaw + angles[hit]
    points = np.column_stack((x + ranges[hit] * np.cos(heading), y + ranges[hit] * np.sin(heading)))
    cells = np.floor((points - (spec.x0, spec.y0)) / spec.res).astype(int)
    inside = np.all((cells >= 0) & (cells < spec.shape), axis=1)
    hits = np.zeros(spec.shape, dtype=bool) if occ is None else np.asarray(occ, dtype=bool).copy()
    hits[tuple(cells[inside].T)] = True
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
    occ = np.asarray(occ, dtype=bool)
    start, goal = tuple(start), tuple(goal)
    nx, ny = occ.shape

    def free(i, j):
        return 0 <= i < nx and 0 <= j < ny and not occ[i, j]

    def heuristic(cell):
        dx, dy = abs(goal[0] - cell[0]), abs(goal[1] - cell[1])
        return max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)

    if not free(*start) or not free(*goal):
        return None, 0
    queue = [(heuristic(start), 0.0, start)]
    parent = {}
    best = {start: 0.0}
    expanded = 0
    moves = tuple((dx, dy, math.hypot(dx, dy))
                  for dx in (-1, 0, 1) for dy in (-1, 0, 1) if dx or dy)
    while queue:
        _, cost, cell = heapq.heappop(queue)
        if cost > best[cell]:
            continue
        expanded += 1
        if cell == goal:
            path = [cell]
            while cell != start:
                cell = parent[cell]
                path.append(cell)
            return path[::-1], expanded
        i, j = cell
        for dx, dy, length in moves:
            nxt = (i + dx, j + dy)
            if not free(*nxt) or (dx and dy and (occ[i, j + dy] or occ[i + dx, j])):
                continue
            candidate = cost + length
            if candidate < best.get(nxt, math.inf) - 1e-12:
                best[nxt] = candidate
                parent[nxt] = cell
                heapq.heappush(queue, (candidate + heuristic(nxt), candidate, nxt))
    return None, expanded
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
    start, goal = np.asarray(start, dtype=float), np.asarray(goal, dtype=float)
    nodes = np.empty((n_iter + 1, 2))
    nodes[0] = start
    cost = np.zeros(n_iter + 1)
    parent = [-1]
    children = [set()]
    finishes = {}
    first_iter = None
    if np.linalg.norm(start - goal) <= goal_tol and is_free(start, goal):
        finishes[0] = float(np.linalg.norm(start - goal))
        first_iter = 0

    for iteration in range(n_iter):
        n = len(parent)
        sample = goal if rng.random() < goal_bias else rng.uniform(bounds[:2], bounds[2:])
        offsets = sample - nodes[:n]
        sq_dist = np.sum(offsets**2, axis=1)
        nearest = int(np.argmin(sq_dist))
        distance = math.sqrt(sq_dist[nearest])
        if distance < 1e-10:
            continue
        point = nodes[nearest] + offsets[nearest] * min(1.0, step / distance)
        if not is_free(nodes[nearest], point):
            continue
        distances = np.linalg.norm(nodes[:n] - point, axis=1)
        nearby = np.flatnonzero((distances <= radius) & (distances > 1e-10))
        scores = cost[:n] + distances
        best = nearest
        for index in nearby[np.argsort(scores[nearby], kind="stable")]:
            if scores[index] >= scores[best] - 1e-12:
                break
            if is_free(nodes[index], point):
                best = int(index)
                break

        nodes[n], cost[n] = point, scores[best]
        parent.append(best)
        children.append(set())
        children[best].add(n)
        for index in nearby:
            new_cost = cost[n] + distances[index]
            if new_cost >= cost[index] - 1e-12 or not is_free(point, nodes[index]):
                continue
            children[parent[index]].remove(index)
            children[n].add(index)
            parent[index] = n
            delta = new_cost - cost[index]
            stack = [index]
            while stack:
                descendant = stack.pop()
                cost[descendant] += delta
                stack.extend(children[descendant])

        last_leg = float(np.linalg.norm(point - goal))
        if last_leg <= goal_tol and is_free(point, goal):
            finishes[n] = last_leg
            if first_iter is None:
                first_iter = iteration

    info = {"n_nodes": len(parent), "cost": math.inf, "first_iter": first_iter}
    if not finishes:
        return None, info
    end = min(finishes, key=lambda i: cost[i] + finishes[i])
    path = [goal] if finishes[end] > 1e-10 else []
    while end >= 0:
        path.append(nodes[end])
        end = parent[end]
    path = np.array(path[::-1])
    path[-1] = goal
    info["cost"] = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))
    return path, info
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    points = np.array(path, dtype=float, copy=True)
    for _ in range(n_iter):
        if len(points) < 3:
            break
        i, j = sorted(rng.choice(len(points), size=2, replace=False))
        if j - i > 1 and is_free(points[i], points[j]):
            points = np.concatenate((points[:i + 1], points[j:]))
    return points
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = resample(path, spacing)
    ab, bc = p[1:-1] - p[:-2], p[2:] - p[1:-1]
    cross = ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0]
    lengths = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ab + bc, axis=1)
    return np.divide(2 * cross, lengths, out=np.zeros_like(cross), where=lengths > 1e-15)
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
    x, y, yaw = pose
    remaining = path[idx:]
    distance_sq = np.sum((remaining - (x, y))**2, axis=1)
    arc = np.cumsum(np.linalg.norm(np.diff(remaining, axis=0), axis=1))
    count = np.searchsorted(arc, 2 * lookahead + 1e-10, side="right") + 1
    offset = int(np.argmin(distance_sq[:count]))
    idx += offset
    candidates = np.flatnonzero(distance_sq[offset:] >= lookahead**2 - 1e-12)
    target = remaining[offset + candidates[0]] if len(candidates) else remaining[-1]
    dx, dy = target - (x, y)
    length = math.hypot(dx, dy)
    if length < 1e-10:
        return 0.0, 0.0, idx, target
    alpha = wrap(math.atan2(dy, dx) - yaw)
    if abs(alpha) > math.pi / 2:
        return 0.0, math.copysign(w_max, alpha), idx, target
    w = 2 * v_ref * math.sin(alpha) / length
    scale = min(1.0, w_max / abs(w)) if w else 1.0
    return v_ref * scale, w * scale, idx, target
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
    path = resample(path, 0.05)
    goal = path[-1]
    state = np.array([*(world.start if start_pose is None else start_pose), 0.0, 0.0], dtype=float)
    traj = [state]
    idx = 0
    status = "timeout"
    for tick in range(int(max_time / DT + 1e-9) + 1):
        distance = math.hypot(*(goal - state[:2]))
        if distance <= goal_tol:
            status = "goal"
            break
        if (tick + 1) * DT > max_time + 1e-9:
            break
        speed = min(v_ref, max(0.1, v_ref * distance / lookahead))
        v, w, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, speed)
        state = unicycle_step(state, v, w)
        traj.append(state)
        if world.collides(state[:2]):
            status = "collision"
            break
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": np.array(traj)}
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
