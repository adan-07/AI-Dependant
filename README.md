# AI Dependant: The Unknown World

Autonomous multi-agent exploration of an unknown, dynamic 3D world.
Course: Artificial Intelligence (group assignment, instructor: Abdullah Bajwa).

Three agents search a 3D world for hidden objects (some stationary, some moving). They cannot see the objects directly. They only receive noisy directional sensor signals, so they must explore, share information, avoid obstacles and avoid hidden defenders. Goal: find as many objects as possible, in as few steps as possible, without losing agents.

## Team

| Member | GitHub | Module |
|---|---|---|
| Adan (leader) | adan-07 | Own 3D simulation, dashboard, integration, experiments (`simulation/`, `run.py`), sensor tuning |
| Hamna Asif | Hamna-Asif05 | Movement: A* path finding, obstacle avoidance (`agents/movement.py`) |
| Umme Hani | aroojfatima97588-ship-it | Sensors: location estimate from signals, signal reliability (`agents/sensors.py`) |
| Aman Fatima | amanf853 | Teamwork and threat avoidance (`agents/teamwork.py`) |

## Installation

Requires Python 3.10 or newer and Git.

```
git clone https://github.com/adan-07/AI-Dependant.git
cd AI-Dependant
python -m pip install -r requirements.txt
```

## Running

| Command | What it does |
|---|---|
| `python run.py` | Our own 3D simulation with the live dashboard in the browser |
| `python run.py --seed 3` | Same, on a different random map (any seed gives a new map) |
| `python run.py --experiments` | Runs 10 random maps, prints a summary and writes `results.csv` |
| `python run.py --mode oracle` | Runs the official campaign against the instructor's Oracle |
| `python main.py` | The instructor's original practice demo (not our system) |

Dashboard ("Unknown World Mission Control"): 3D map with agent trails, found/step/active-agent counters, battery per agent, objects-found-over-time graph and a discovery log. Drag to rotate, scroll to zoom. Buttons: 3D view, Top view, Trails on/off. The run stops as soon as all objects are found.

### Oracle credentials

Put the instructor's URL, team ID and key into `config.yaml`:

```
base_url: <oracle url>
team_id: <team id>
api_key: <team key>
timeout: 60.0
```

`config.yaml` is listed in `.gitignore`. **Never commit credentials.**

## Project structure

```
run.py                 Agent loop; connects all modules; simulation, experiments and Oracle modes
agents/
  movement.py          A* path finding, obstacle avoidance (Hamna)
  sensors.py           Object localisation from signals, signal reliability (Umme Hani)
  teamwork.py          Map sharing between agents, threat escape (Aman Fatima)
simulation/
  world.py             Our own 3D world: random buildings, 5 objects (2 moving), 2 defenders
  viewer.py/.html      Browser dashboard
results.csv            Output of the experiments
```

## How the system works

Each step, every active agent does the following:

1. **Observe.** It receives its position, nearby obstacles, noisy object signals and noisy threat signals.
2. **Locate** (`sensors.py`). Signals from all agents go into one shared `Tracker`. Where several signal lines cross, a weighted least-squares fit gives the object position. The fit is accepted only if the lines are consistent and come from places far enough apart. A reliable estimate is reported as a discovery.
3. **Decide a goal** (`teamwork.py`). If a reliable threat is close, the goal is a point away from it. If an object signal is present, the agent follows it (slightly sideways, to see it from a second angle). Otherwise it receives an unexplored checkpoint from its own strip of the map that no teammate is heading to.
4. **Move** (`movement.py`). A* plans a path around known obstacles, the path is smoothed, and the agent takes one step of at most 4 units.

## Algorithms and why we chose them

| Part | Technique | Why |
|---|---|---|
| Navigation | **A\*** on a coarse 3D grid, with exact line-vs-box wall tests and path smoothing | Optimal and fast; the exact wall test cannot miss thin walls and agents do not freeze next to a wall |
| Localisation | **Weighted least-squares triangulation** with outlier removal and signal ageing | One signal is noisy, but many lines from different places cross near the object. Strong, near and recent signals count more, which also helps with moving objects |
| False-report control | Minimum distance between signal origins (`MIN_BASELINE = 8`) and a tight fit error (`MAX_ERROR = 1.0`) | Lines from nearly one spot are almost parallel, so their crossing is unreliable |
| Coordination | Shared tracker, map split into 3 strips, checkpoint scoring ("near me, far from teammates") | Agents do not repeat each other's work and every agent benefits from every signal |
| Safety | Reliable threat signals (confidence at least 0.5) trigger an escape move away from the threat, trying many directions so corners and walls are handled | Keeps agents alive |

## Results

All numbers come from **our own simulation**, random maps (seeds 1 to 30), 5 objects each, 3 agents, 150 steps maximum. `python run.py --experiments` reproduces the 10-map table in `results.csv`.

Development history on the 30 maps:

| Version | Objects found (of 150) | Avg step of last find |
|---|---|---|
| First version (separate sensing, small steps) | 137 | n/a |
| Shared tracker and step size 4 | 148 | 52.6 |
| + new movement (exact wall test, smoothing) | 146 | 43.2 |
| + new teamwork (map strips, better escape) | 147 | 35.3 |
| + tuned sensors (baseline check, tight fit) | **150** | **26.4** |

Final system: 150 of 150 objects found, 0 agents lost, 821 steps in total over 30 maps. On noisy signals (25% of readings missing, a false signal in 30% of steps) it still found 148 of 150 with 0 agents lost.

**Oracle results (official campaign, Easy level):**

| Item | Result |
| --- | --- |
| Beacons found | 7 of 8 (87.5%) |
| Steps used | 500 of 500 |
| Agents destroyed | 0 of 3 |
| Step of the last find | 453 |

The official server was slow (about 20 to 40 seconds per step), so one run took more than four hours. `run.py` retries when the network fails and makes the step shorter if the server refuses a step. Only the Easy level was finished in full.

## Limitations and future work

- Most results are measured in our own simulator, which is simpler than the Oracle. On the Oracle we finished only the Easy level (7 of 8). Harder levels were not tested.
- The step size (`STEP` in `run.py`) is tuned for our simulation and may need lowering for the Oracle.
- Coordination is rule-based. Learning-based exploration (for example reinforcement learning) is a possible improvement.
- Moving objects are handled only by down-weighting old signals; we do not track their velocity.

## AI development disclosure

AI assistant used: Claude (Anthropic).

- Claude wrote the first version of the simulation, dashboard, `run.py` and the first versions of the three agent modules, helped with Git and debugging, and tuned the sensor thresholds with the experiments above.
- Hamna's `movement.py`, Umme Hani's `Tracker` improvements and Aman Fatima's `teamwork.py` improvements were developed by the members (with AI help). Commits made by Adan on a member's behalf say "pushed by Adan" in the message.
- Each member can explain their module. *(Each member: add what you changed and tested.)*

## Individual contributions

- **Adan:** I set up the project and the GitHub repo and joined the three parts (movement, teamwork and sensing) into one program. I built our test world and the 3D dashboard, and wrote run.py, which also talks to the official Oracle server. I tested each new version on 30 maps and kept only the changes that gave a better score. On the official Easy run I found 7 of 8 beacons with 0 agents lost. I also wrote the README and this report.
- **Hamna Asif:** I made the movement part with help from Claude. It uses A* search to find a path around blocks and keeps a safe gap from them. It also smooths the path, so the agent can skip extra turns. With Claude, I tested changing the safe gap from 0.6 to 3.0 on 15 small maps. The agent still reached every goal, but the average trip grew a little, from about 65 to 66 steps.
- **Umme Hani**:I made the sensing part with help from Claude. It saves each beacon signal as a line and guesses the beacon's place where the lines cross, ignoring far-off lines and giving old ones less weight. It trusts a guess only when the signals come from places at least 8 units apart and the crossing error is below 1.0. I ran our test world with it, and the agents found all 5 of 5 objects in 23 steps, with all 3 agents still active.
- **Aman Fatima:** I made the teamwork part with help from Claude. It gives each agent its own strip of the map and picks the next checkpoint to visit. It also moves an agent away when a defender is close. With Claude, I tested changing the own-strip penalty from 3 to 30 in a small test without blocks. Visiting all checkpoints became slower, about 226 turns instead of 200.
