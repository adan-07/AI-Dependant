# Unknown World Team Starter

Run `python main.py` for an offline local 3D practice simulation with moving agents, beacons, defenders, and possible agent destruction. The browser view shows live state from the local Python simulator; keep the terminal open and close the browser tab when done. It does not need credentials or contact the Oracle. When you are ready for the official campaign, fill in `config.yaml` with the instructor's credentials and run `python main.py --mode oracle`.
## Movement Module (Hamna)

The `movement.py` module is responsible for agent movement and pathfinding in the 3D simulation.

### Features
- **A* Pathfinding:** Finds a suitable path from the starting position to the target.
- **Obstacle Avoidance:** Helps agents avoid walls and obstacles.
- **Safe Movement:** Checks whether the next position is blocked before moving.
- **3D Navigation:** Supports movement in three dimensions (X, Y, Z).

### Main Functions
- `blocked()` – Checks whether a position contains an obstacle.
- `clear_line()` – Checks whether there is a clear path between two positions.
- `find_path()` – Uses the A* algorithm to find a path.
- `next_position()` – Calculates the agent's next movement position.

### Developer
**Hamna Asif** – Movement Module (Pathfinding & Obstacle Avoidance)
