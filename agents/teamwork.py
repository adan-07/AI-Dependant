
"""Aman Fatima: teamwork aur khatre se bachao."""
import math
import random

from .movement import blocked


class Team:
    def __init__(self, dims, seed=1):
        self.dims = dims
        self.rng = random.Random(seed)
        x, y, z = dims

        # poori duniya ke checkpoints: har agent alag jagah jata hai
        self.points = [
            (x * a / 8, y * 0.2, z * b / 8)
            for a in (1, 3, 5, 7)
            for b in (1, 3, 5, 7)
        ]
        self.goals = {}

    def goal(self, agent_id, position, obstacles):
        current = self.goals.get(agent_id)

        if current and math.dist(position, current) > 5 and not blocked(current, obstacles):
            return current

        taken = list(self.goals.values())
        self.points = [
            p for p in self.points if math.dist(position, p) > 5
        ]

        free = [
            p for p in self.points
            if p not in taken and not blocked(p, obstacles)
        ]

        if free:
            current = min(free, key=lambda p: math.dist(position, p))
        else:
            current = tuple(
                self.rng.uniform(0, d) for d in self.dims
            )

        self.goals[agent_id] = current
        return current

    def escape(self, position, threats):
        """Khatra qareeb ho to ulti taraf ka goal do, warna None."""
        danger = [
            t for t in threats if t.signal_strength > 0.6
        ]

        if not danger:
            return None

        away = [
            -sum(t.estimated_direction[i] * t.signal_strength for t in danger)
            for i in range(3)
        ]

        size = math.hypot(*away) or 1.0

        return tuple(
            min(
                self.dims[i],
                max(0.0, position[i] + away[i] / size * 10)
            )
            for i in range(3)
        )
