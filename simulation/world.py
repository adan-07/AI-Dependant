"""Adan: our own 3D simulation. Each seed gives a new random map."""
import math
import random

from abdullah_unknown_world import Agent, Observation, SensorReading, StepResult, ThreatSignal


class Simulation:
    dims = (60.0, 20.0, 60.0)

    def __init__(self, seed=1, max_steps=150):
        self.seed, self.max_steps = seed, max_steps

    def _point(self, low=12.0):
        return [self.rng.uniform(low, 58), self.rng.uniform(1, 8), self.rng.uniform(low, 58)]

    def reset(self):
        self.rng = random.Random(self.seed)
        self.tick = 0
        self.agents, self.found, self.visited = {}, set(), set()
        self.events = []
        self.obstacles = []
        for _ in range(6):
            x, _, z = self._point()
            h = self.rng.uniform(5, 12)
            self.obstacles.append({"center": [x, h / 2, z], "size": [self.rng.uniform(4, 9), h, self.rng.uniform(4, 9)]})
        self.beacons = []
        while len(self.beacons) < 5:
            p = self._point()
            if not self._inside(p):
                # the last two objects move
                speed = 0.15 if len(self.beacons) >= 3 else 0.0
                angle = self.rng.uniform(0, math.tau)
                self.beacons.append({"p": p, "v": [speed * math.cos(angle), 0, speed * math.sin(angle)]})
        self.defenders = [self._point(25), self._point(25)]
        return {"episode_id": f"sim-{self.seed}", "max_steps": self.max_steps, "difficulty": "our-sim"}

    def _inside(self, p):
        return any(all(abs(p[i] - o["center"][i]) <= o["size"][i] / 2 for i in range(3)) for o in self.obstacles)

    def register_agents(self, count):
        for n in range(count):
            self.agents[f"agent-{n + 1}"] = {"p": (1.0 + n * 3, 2.0, 1.0), "battery": 100.0, "dead": False, "path": [(1.0 + n * 3, 2.0, 1.0)]}
        return tuple(Agent(a) for a in self.agents)

    def _signal(self, cls, position, target, reach, noise):
        distance = math.dist(position, target)
        if distance > reach or distance == 0:
            return None
        v = [(target[i] - position[i]) / distance + self.rng.uniform(-noise, noise) for i in range(3)]
        size = math.hypot(*v)
        return cls(1 - distance / reach, tuple(x / size for x in v), 0.7, self.tick)

    def _observe(self, agent_id):
        a = self.agents[agent_id]
        p = a["p"]
        readings = [] if a["dead"] else [self._signal(SensorReading, p, b["p"], 18, 0.08) for b in self.beacons]
        threats = [] if a["dead"] else [self._signal(ThreatSignal, p, d, 16, 0.15) for d in self.defenders]
        near = tuple(o for o in self.obstacles if math.dist(p, o["center"]) <= 20)
        return Observation(
            agent_id, self.tick, p, self.dims, near, tuple(filter(None, readings)), a["battery"],
            self.tick >= self.max_steps, tuple(filter(None, threats)), a["dead"],
        )

    def step(self, actions=(), observe_agent_ids=()):
        if actions:
            self.tick += 1
            for b in self.beacons:
                for i in (0, 2):
                    b["p"][i] += b["v"][i]
                    if not 2 < b["p"][i] < 58:
                        b["v"][i] *= -1
        for action in actions:
            a = self.agents[action.agent_id]
            if a["dead"] or self._inside(action.position) or math.dist(a["p"], action.position) > 6:
                continue
            a["battery"] -= math.dist(a["p"], action.position) * 0.015
            a["p"] = tuple(action.position)
            a["path"].append(a["p"])
            self.visited.add(tuple(int(v // 10) for v in a["p"]))
            a["dead"] = any(math.dist(a["p"], d) <= 2.5 for d in self.defenders)
        return StepResult((), tuple(self._observe(i) for i in observe_agent_ids))

    def report_discovery(self, agent_id, estimate):
        for n, b in enumerate(self.beacons):
            if n not in self.found and math.dist(estimate, b["p"]) <= 3:
                self.found.add(n)
                who = agent_id.replace("agent-", "Agent ")
                self.events.append({"step": self.tick, "text": f"{who} found object {n + 1}"})
                return {"accepted": True}
        return {"accepted": False}

    def all_found(self):
        return len(self.found) == len(self.beacons)

    def finish(self):
        return {
            "seed": self.seed, "steps": self.tick, "found": len(self.found), "total": len(self.beacons),
            "agents_lost": sum(a["dead"] for a in self.agents.values()),
            "visited_cells": len(self.visited),
        }

    def viewer_state(self):
        return {
            "tick": getattr(self, "tick", 0), "found": list(self.found), "max_steps": self.max_steps,
            "events": self.events, "explored": len(self.visited),
            "moving": [any(b["v"]) for b in self.beacons],
            "obstacles": self.obstacles, "defenders": self.defenders,
            "beacons": [b["p"] for b in self.beacons],
            "agents": [{"p": a["p"], "dead": a["dead"], "battery": a["battery"], "path": a["path"][-25:]} for a in list(self.agents.values())],
        }
