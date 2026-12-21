"""Sensors module.

Umme Hani: detect_signals, analyze_signals (signal reading and reliability check).
Tracker: estimates hidden object positions from signals (least squares).
"""
import math

MIN_RAYS = 4


class Tracker:
    def __init__(self):
        self.rays = []      # (agent position, signal direction, time)
        self.reported = []  # positions already reported

    def add(self, position, readings, time):
        for r in readings:
            if r.signal_strength < 0.1:
                continue
            # ignore signals from already reported objects
            if any(self._ray_distance(position, r.estimated_direction, p) < 3 for p in self.reported):
                continue
            self.rays.append((position, r.estimated_direction, time))
        self.rays = [x for x in self.rays if time - x[2] <= 12]

    @staticmethod
    def _ray_distance(origin, direction, point):
        v = [point[i] - origin[i] for i in range(3)]
        t = max(0.0, sum(v[i] * direction[i] for i in range(3)))
        return math.dist(point, [origin[i] + direction[i] * t for i in range(3)])

    def estimate(self):
        """Point where several signal lines meet (least squares)."""
        best = []
        for origin, direction, _ in self.rays:
            probe = [origin[i] + direction[i] * 8 for i in range(3)]
            group = [x for x in self.rays if self._ray_distance(x[0], x[1], probe) < 4]
            if len(group) > len(best):
                best = group
        if len(best) < MIN_RAYS:
            return None
        a = [[0.0] * 3 for _ in range(3)]
        b = [0.0] * 3
        for origin, d, _ in best:
            for i in range(3):
                for j in range(3):
                    m = (i == j) - d[i] * d[j]
                    a[i][j] += m
                    b[i] += m * origin[j]
        point = self._solve(a, b)
        if point is None:
            return None
        error = sum(self._ray_distance(o, d, point) for o, d, _ in best) / len(best)
        return tuple(point) if error < 1.5 else None

    @staticmethod
    def _solve(a, b):
        m = [row + [value] for row, value in zip(a, b)]
        for c in range(3):
            p = max(range(c, 3), key=lambda r: abs(m[r][c]))
            if abs(m[p][c]) < 0.05:  # lines are nearly parallel
                return None
            m[c], m[p] = m[p], m[c]
            for r in range(3):
                if r != c:
                    f = m[r][c] / m[c][c]
                    m[r] = [x - f * y for x, y in zip(m[r], m[c])]
        return [m[i][3] / m[i][i] for i in range(3)]

    def mark_reported(self, point):
        self.reported.append(point)
        self.rays = [x for x in self.rays if self._ray_distance(x[0], x[1], point) >= 3]


# ---- Umme Hani's signal analysis ----
def detect_signals(observation):
    """Read available sensor and threat signals."""
    sensor_readings = observation.sensor_readings
    threat_signals = observation.threat_signals

    detected_signals = []

    for signal in threat_signals:
        detected_signals.append({
            "strength": signal.signal_strength,
            "direction": signal.estimated_direction,
            "confidence": signal.confidence,
            "timestamp": signal.timestamp
        })

    return {
        "sensor_readings": sensor_readings,
        "threat_signals": detected_signals
    }


def analyze_signals(observation):
    """Analyze detected signals and their confidence."""
    signals = detect_signals(observation)
    analyzed = []

    for signal in signals["threat_signals"]:
        analyzed.append({
            **signal,
            "reliable": signal["confidence"] >= 0.5
        })

    return analyzed


def reliable_threats(observation):
    """Threat signals that analyze_signals marks as reliable (used by run.py)."""
    flags = [s["reliable"] for s in analyze_signals(observation)]
    return tuple(t for t, ok in zip(observation.threat_signals, flags) if ok)
