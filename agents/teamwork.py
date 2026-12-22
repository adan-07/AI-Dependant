"""Aman Fatima: teamwork and staying safe from threats."""
import math
import random

from .movement import MOVES, blocked


class Team:
    def __init__(self, dims, seed=1):
        self.dims = dims
        self.rng = random.Random(seed)
        # checkpoints over the whole world: each agent goes to a different one
        self.points = self._checkpoints(0.2)
        self.next_layers = [0.6, 0.9]  # searched after the first layer is done
        self.goals = {}
        self.seen = set()  # checkpoints that some agent has already visited
        self.regions = {}  # agent_id -> which strip of the map it owns (0, 1, 2)
        self.obstacles = []  # remembered so that escape() can avoid walls

    def _checkpoints(self, height):
        x, y, z = self.dims
        return [(x * a / 8, y * height, z * b / 8) for a in (1, 3, 5, 7) for b in (1, 3, 5, 7)]

    def goal(self, agent_id, position, obstacles):
        self.obstacles = obstacles
        # forget every checkpoint this agent is close to, even while passing by
        self.seen.update(p for p in self.points if math.dist(position, p) <= 5)
        self.points = [p for p in self.points if p not in self.seen]
        current = self.goals.get(agent_id)
        others = [g for a, g in self.goals.items() if a != agent_id]
        if current and current not in self.seen and math.dist(position, current) > 5 and not blocked(current, obstacles):
            return current
        # a checkpoint inside a wall can never be reached, so do not wait for it
        while self.next_layers and all(blocked(p, obstacles) for p in self.points):
            self.points = self._checkpoints(self.next_layers.pop(0))
        free = [p for p in self.points if p not in others and not blocked(p, obstacles)]
        # split the map into 3 strips along x, one for each agent
        region = self.regions.setdefault(agent_id, len(self.regions) % 3)
        if free:
            # near to me, but far from where my teammates are going
            def score(p):
                spread = min((math.dist(p, g) for g in others), default=0.0)
                # small extra cost for leaving my own strip (not a hard rule)
                outside = min(2, int(p[0] * 3 / self.dims[0])) != region
                return math.dist(position, p) - 0.5 * spread + 3 * outside

            current = min(free, key=score)
        else:
            for _ in range(20):  # try to find a random point that is not in a wall
                current = tuple(self.rng.uniform(0, d) for d in self.dims)
                if not blocked(current, obstacles):
                    break
        self.goals[agent_id] = current
        return current

    def escape(self, position, threats):
        """If a threat is near, return a safe goal away from it, else None."""
        danger = [t for t in threats if t.signal_strength > 0.6]
        if not danger:
            return None
        away = [-sum(t.estimated_direction[i] * t.signal_strength for t in danger) for i in range(3)]
        size = math.hypot(*away)
        if size < 0.2:  # threats on opposite sides cancel out, so move sideways
            d = max(danger, key=lambda t: t.signal_strength).estimated_direction
            away = [-d[2], 0.0, d[0]] if (d[0] or d[2]) else [1.0, 0.0, 0.0]
            size = math.hypot(*away)
        away = [v / size for v in away]

        # Try many directions and keep the one that ends farthest from the threat.
        # This also works in corners and next to walls.
        threat = [position[i] - away[i] * 10 for i in range(3)]
        best, best_score = position, -math.inf
        for move in [away] + MOVES:
            length = math.hypot(*move)
            point = tuple(
                min(self.dims[i], max(0.0, position[i] + move[i] / length * 10)) for i in range(3)
            )
            if blocked(point, self.obstacles):
                continue
            score = math.dist(point, threat)
            if score > best_score:
                best, best_score = point, score
        return best
