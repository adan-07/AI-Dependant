"""Hamna: movement. Find a path with A* and stay away from walls."""
import heapq
import itertools
import math

MOVES = [m for m in itertools.product((-1, 0, 1), repeat=3) if any(m)]
MARGIN = 0.6  # minimum distance to keep from walls


def blocked(point, obstacles):
    return any(
        all(abs(point[i] - o["center"][i]) <= o["size"][i] / 2 + MARGIN for i in range(3))
        for o in obstacles
    )


def _hits_box(a, b, center, size, margin):
    """True if the straight line a-b touches the box (exact test, no sampling)."""
    enter, leave = 0.0, 1.0
    for i in range(3):
        low = center[i] - size[i] / 2 - margin
        high = center[i] + size[i] / 2 + margin
        move = b[i] - a[i]
        if move == 0:
            if a[i] < low or a[i] > high:
                return False
            continue
        t1, t2 = (low - a[i]) / move, (high - a[i]) / move
        enter, leave = max(enter, min(t1, t2)), min(leave, max(t1, t2))
        if enter > leave:
            return False
    return True


def clear_line(a, b, obstacles):
    for o in obstacles:
        # If we already start inside the safety margin, only avoid the real wall,
        # so the agent can get out instead of freezing.
        inside = all(abs(a[i] - o["center"][i]) <= o["size"][i] / 2 + MARGIN for i in range(3))
        if _hits_box(a, b, o["center"], o["size"], 0.0 if inside else MARGIN):
            return False
    return True


def find_path(start, goal, obstacles, dims):
    """A* on a grid. Returns a list of points, beginning at start."""
    start = tuple(start)
    cell = max(2.0, max(dims) / 30)
    top = tuple(int(d // cell) for d in dims)
    to_point = lambda c: tuple(min(dims[i], c[i] * cell) for i in range(3))
    first = tuple(min(top[i], max(0, round(start[i] / cell))) for i in range(3))

    queue, came, cost = [], {}, {}
    # Begin only from nearby cells that can be reached safely from the real position
    for move in MOVES + [(0, 0, 0)]:
        node = tuple(first[i] + move[i] for i in range(3))
        if any(node[i] < 0 or node[i] > top[i] for i in range(3)):
            continue
        point = to_point(node)
        if blocked(point, obstacles) or not clear_line(start, point, obstacles):
            continue
        cost[node], came[node] = math.dist(start, point), None
        heapq.heappush(queue, (cost[node] + math.dist(point, goal), node))

    best, best_gap, done = None, math.dist(start, goal), set()
    while queue and len(done) < 6000:
        _, node = heapq.heappop(queue)
        if node in done:  # skip cells that were already explored
            continue
        done.add(node)
        here = to_point(node)
        gap = math.dist(here, goal)
        if best is None or gap < best_gap:
            best, best_gap = node, gap
        if gap <= cell and clear_line(here, goal, obstacles):
            best = node
            break
        for move in MOVES:
            nxt = tuple(node[i] + move[i] for i in range(3))
            if nxt in done or any(nxt[i] < 0 or nxt[i] > top[i] for i in range(3)):
                continue
            there = to_point(nxt)
            new_cost = cost[node] + math.dist(here, there)
            if new_cost >= cost.get(nxt, math.inf):
                continue
            if blocked(there, obstacles) or not clear_line(here, there, obstacles):
                continue
            cost[nxt], came[nxt] = new_cost, node
            heapq.heappush(queue, (new_cost + math.dist(there, goal), nxt))

    path = []
    while best is not None:
        path.append(to_point(best))
        best = came[best]
    path = [start] + path[::-1]
    if clear_line(path[-1], goal, obstacles) and not blocked(goal, obstacles):
        path.append(tuple(goal))
    return path


def next_position(position, goal, obstacles, dims, step=2.5):
    """One step towards the goal."""
    if clear_line(position, goal, obstacles):
        target = goal  # straight line is free, no need to run A*
    else:
        path = find_path(position, goal, obstacles, dims)
        target = position
        # Path smoothing: head for the farthest path point we can see
        for point in reversed(path[1:]):
            if clear_line(position, point, obstacles):
                target = point
                break
    distance = math.dist(position, target) or 1.0
    scale = min(1.0, step / distance)
    point = tuple(
        min(dims[i], max(0.0, position[i] + (target[i] - position[i]) * scale))
        for i in range(3)
    )
    return point if clear_line(position, point, obstacles) else position
