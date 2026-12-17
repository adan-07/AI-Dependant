
"""Hamna: movement. A* se raasta dhoondna aur deewaron se bachna."""
import heapq
import itertools
import math

MOVES = [m for m in itertools.product((-1, 0, 1), repeat=3) if any(m)]
MARGIN = 0.6  # deewar se itni doori rakho


def blocked(point, obstacles):
    return any(
        all(abs(point[i] - o["center"][i]) <= o["size"][i] / 2 + MARGIN for i in range(3))
        for o in obstacles
    )


def clear_line(a, b, obstacles):
    return not any(
        blocked(tuple(a[i] + (b[i] - a[i]) * t / 10 for i in range(3)), obstacles)
        for t in range(1, 11)
    )


def find_path(start, goal, obstacles, dims):
    """Grid par A*. Points ki list deta hai."""
    cell = max(2.0, max(dims) / 30)
    top = tuple(int(d // cell) for d in dims)
    to_cell = lambda p: tuple(min(top[i], max(0, round(p[i] / cell))) for i in range(3))
    to_point = lambda c: tuple(min(dims[i], c[i] * cell) for i in range(3))
    first, last = to_cell(start), to_cell(goal)
    queue, came, cost = [(0.0, first)], {first: None}, {first: 0.0}
    best = first
    while queue and len(came) < 4000:
        _, node = heapq.heappop(queue)
        if math.dist(node, last) < math.dist(best, last):
            best = node
        if node == last:
            break
        for move in MOVES:
            nxt = tuple(node[i] + move[i] for i in range(3))
            if any(nxt[i] < 0 or nxt[i] > top[i] for i in range(3)):
                continue
            if blocked(to_point(nxt), obstacles):
                continue
            new_cost = cost[node] + math.dist(node, nxt)
            if new_cost < cost.get(nxt, math.inf):
                cost[nxt], came[nxt] = new_cost, node
                heapq.heappush(queue, (new_cost + math.dist(nxt, last), nxt))
    path = []
    while best is not None:
        path.append(to_point(best))
        best = came[best]
    return path[::-1]


def next_position(position, goal, obstacles, dims, step=2.5):
    """Goal ki taraf aik qadam."""
    path = find_path(position, goal, obstacles, dims)
    target = goal if clear_line(position, goal, obstacles) else None
    if target is None:
        for point in path[1:4]:
            if clear_line(position, point, obstacles):
                target = point
    if target is None:
        target = path[1] if len(path) > 1 else goal
    distance = math.dist(position, target) or 1.0
    scale = min(1.0, step / distance)
    point = tuple(
        min(dims[i], max(0.0, position[i] + (target[i] - position[i]) * scale))
        for i in range(3)
    )
    return point if not blocked(point, obstacles) else position
