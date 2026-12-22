"""Umme Hani: sensors. Estimate the position of a hidden item from signals."""
import math

MIN_RAYS = 4
PROBES = (4, 8, 12, 16, 20)  # distances to try along each signal line
SEEDS = 9  # only the newest signals propose places (faster)
MAX_ERROR = 1.0  # average miss distance allowed for a report (tested: 1.0 beats 1.5)
OUTLIER = 2.0  # rays missing the estimate by more than this are dropped
MIN_BASELINE = 8.0  # signals must come from places at least this far apart: lines from nearly
# the same spot are almost parallel, so their crossing point is unreliable (tested: 8 beats 0, 5, 10, 12)


class Tracker:
    def __init__(self):
        self.rays = []      # (agent position, signal direction, time, strength)
        self.reported = []  # places that were already reported

    def add(self, position, readings, time):
        for r in readings:
            if r.signal_strength < 0.1:
                continue
            # ignore signals from an item that was already reported
            if any(self._ray_distance(position, r.estimated_direction, p) < 3 for p in self.reported):
                continue
            self.rays.append((position, r.estimated_direction, time, r.signal_strength))
        self.rays = [x for x in self.rays if time - x[2] <= 12]

    @staticmethod
    def _ray_distance(origin, direction, point):
        v = [point[i] - origin[i] for i in range(3)]
        t = max(0.0, sum(v[i] * direction[i] for i in range(3)))
        return math.dist(point, [origin[i] + direction[i] * t for i in range(3)])

    def estimate(self):
        """Find where many signal lines meet (least squares)."""
        groups = []
        for origin, direction, _, _ in self.rays[-SEEDS:]:
            for far in PROBES:  # the item can be near or far, so try several distances
                probe = [origin[i] + direction[i] * far for i in range(3)]
                group = [x for x in self.rays if self._ray_distance(x[0], x[1], probe) < 4]
                if len(group) >= MIN_RAYS and group not in groups:
                    groups.append(group)
        # biggest group first; if it gives no good point, try the next ones
        for group in sorted(groups, key=len, reverse=True)[:10]:
            point = self._fit(group)
            if point is not None:
                return point
        return None

    def _fit(self, group):
        """Weighted least squares: strong and nearby signals count more."""
        point = None
        for _ in range(3):  # solve again using distances from the last answer
            point = self._solve(*self._equations(group, point))
            if point is None:
                return None
        # outlier removal: drop rays that miss the point badly, then solve again
        good = [x for x in group if self._ray_distance(x[0], x[1], point) < OUTLIER]
        if len(good) < MIN_RAYS:
            return None
        if len(good) < len(group):
            group = good
            point = self._solve(*self._equations(group, point))
            if point is None:
                return None
        error = sum(self._ray_distance(o, d, point) for o, d, _, _ in group) / len(group)
        spread = max(math.dist(a[0], b[0]) for a in group for b in group)
        return tuple(point) if error < MAX_ERROR and spread >= MIN_BASELINE else None

    @staticmethod
    def _equations(group, guess):
        a = [[0.0] * 3 for _ in range(3)]
        b = [0.0] * 3
        newest = max(x[2] for x in group)
        for origin, d, time, strength in group:
            weight = strength * 0.85 ** (newest - time)  # old signals count less (moving items)
            if guess is not None:  # a small angle error matters more when far away
                weight /= max(math.dist(origin, guess), 2.0) ** 2 / 100
            for i in range(3):
                for j in range(3):
                    m = weight * ((i == j) - d[i] * d[j])
                    a[i][j] += m
                    b[i] += m * origin[j]
        return a, b

    @staticmethod
    def _solve(a, b):
        m = [row + [value] for row, value in zip(a, b)]
        for c in range(3):
            p = max(range(c, 3), key=lambda r: abs(m[r][c]))
            if abs(m[p][c]) < 0.05:  # lines are almost parallel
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
