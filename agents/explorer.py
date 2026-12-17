def choose_position(observation, step_size=1.0):
    """Choose a nearby point not inside a reported obstacle box."""
    x, y, z = observation.own_position
    dx, dy, dz = observation.world_dimensions
    candidates = (
        (x + step_size, y, z), (x, y, z + step_size),
        (x - step_size, y, z), (x, y, z - step_size),
        (x, y + step_size, z), (x, y - step_size, z),
    )
    for point in candidates:
        if any(value < 0 or value > limit for value, limit in zip(point, (dx, dy, dz))):
            continue
        blocked = False
        for obstacle in observation.nearby_obstacles:
            center, size = obstacle["center"], obstacle["size"]
            if all(abs(point[i] - center[i]) <= size[i] / 2 for i in range(3)):
                blocked = True
                break
        if not blocked:
            return point
    raise RuntimeError("No nearby legal move found; request a fresh observation.")
