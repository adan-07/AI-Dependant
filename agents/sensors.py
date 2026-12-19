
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
