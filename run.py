"""All parts are connected here.
  python run.py                 our simulation with 3D view
  python run.py --experiments   10 random maps, writes results.csv
  python run.py --mode oracle   official instructor run (be careful!)
"""
import argparse
import csv
import time

from abdullah_unknown_world import (
    Action, OracleClient, OracleConnectionError, OracleError, OracleRequestError, OracleTimeoutError,
)
from abdullah_unknown_world.config import load_config

from agents.movement import next_position
from agents.sensors import Tracker, reliable_threats
from agents.teamwork import Team
from simulation.world import Simulation
from simulation import viewer

STEP = 4.0  # distance an agent moves in one step
NETWORK_ERRORS = (OracleConnectionError, OracleTimeoutError)


def retry(call, *args, **kwargs):
    """Repeat a network call while the connection is down (up to about 10 minutes)."""
    for attempt in range(1, 121):
        try:
            return call(*args, **kwargs)
        except NETWORK_ERRORS as error:
            if attempt == 120:
                raise
            print(f"Connection problem ({error}). Retrying in 5 seconds... ({attempt}/120)")
            time.sleep(5)


def play(world, max_steps, delay=0.0):
    agents = retry(world.register_agents, 3)
    ids = [a.agent_id for a in agents]
    obs = {o.agent_id: o for o in retry(world.step, observe_agent_ids=ids).observations}
    shared = Tracker()  # all agents share their sensor signals
    trackers = {i: shared for i in ids}
    found_steps = []
    team = Team(obs[ids[0]].world_dimensions)
    obstacles = {}  # map shared by all agents
    reported = []
    step = STEP  # shrinks automatically if the Oracle rejects a move as too long
    rejected = 0

    started = time.time()
    for turn in range(max_steps):
        # stop early when the world can confirm every object is found
        if getattr(world, "all_found", lambda: False)():
            break
        if turn % 10 == 0 and hasattr(world, "status"):
            # public Oracle status: one cheap request every 10 steps
            status = retry(world.status)
            print(
                f"Step {turn}/{max_steps} | found {status['discovered_count']}/{status['total_beacons']} "
                f"| active agents {status['active_agents']} | {(time.time() - started) / 60:.0f} min"
            )
            if status["total_beacons"] and status["discovered_count"] >= status["total_beacons"]:
                print("All objects found. Finishing the run.")
                break
        actions = []
        for agent_id in ids:
            o = obs[agent_id]
            if o.agent_destroyed or o.episode_done or o.battery <= 1:
                continue
            for ob in o.nearby_obstacles:
                obstacles[str(ob["center"])] = ob
            walls = list(obstacles.values())
            tracker = trackers[agent_id]
            tracker.reported = reported
            tracker.add(o.own_position, o.sensor_readings, o.timestamp)
            guess = tracker.estimate()
            if guess and all(0 <= guess[i] <= o.world_dimensions[i] for i in range(3)):
                reply = retry(world.report_discovery, agent_id, guess)
                if reply.get("accepted"):
                    found_steps.append(o.timestamp)
                    print(f"Step {o.timestamp}: object found", [round(v, 1) for v in guess])
                tracker.mark_reported(guess)
                guess = None
            goal = team.escape(o.own_position, reliable_threats(o))
            if goal is None and o.sensor_readings:
                best = max(o.sensor_readings, key=lambda r: r.signal_strength)
                d = best.estimated_direction
                if not any(tracker._ray_distance(o.own_position, d, p) < 3 for p in reported):
                    # move slightly sideways to see the signal from two angles
                    side = (-d[2], 0, d[0])
                    goal = guess or tuple(
                        min(o.world_dimensions[i], max(0, o.own_position[i] + d[i] * 5 + side[i] * 3))
                        for i in range(3)
                    )
            goal = goal or team.goal(agent_id, o.own_position, walls)
            position = next_position(o.own_position, goal, walls, o.world_dimensions, step)
            actions.append(Action(agent_id, position, o.timestamp + 1))
        if not actions:
            break
        try:
            result = world.step(actions, observe_agent_ids=[a.agent_id for a in actions])
        except OracleRequestError as error:
            # Most likely the step was too long. Use shorter steps, refresh the
            # observations (the world may already have moved) and try again.
            rejected += 1
            step = max(1.0, step * 0.6)
            print(f"Move rejected ({error}). Step size is now {step:.1f}")
            if rejected > 12:
                raise
            obs.update((o.agent_id, o) for o in retry(world.step, observe_agent_ids=ids).observations)
            continue
        except NETWORK_ERRORS as error:
            # The connection dropped. We do not know if the move arrived, so wait,
            # re-read the real positions from the Oracle and carry on from there.
            print(f"Connection lost ({error}). Waiting for it to come back...")
            obs.update((o.agent_id, o) for o in retry(world.step, observe_agent_ids=ids).observations)
            continue
        obs.update((o.agent_id, o) for o in result.observations)
        time.sleep(delay)
    summary = dict(retry(world.finish))
    summary["last_find_step"] = max(found_steps, default=0)
    return summary


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=("sim", "oracle"), default="sim")
    parser.add_argument("--experiments", action="store_true")
    parser.add_argument("--seed", type=int, default=1)
    args = parser.parse_args()

    if args.mode == "oracle":
        c = load_config("config.yaml")
        if c.api_key.startswith("replace-with"):
            raise SystemExit("Fill in config.yaml with the instructor's details first.")
        try:
            with OracleClient(c.base_url, c.team_id, c.api_key, c.timeout) as oracle:
                while True:
                    episode = oracle.reset()
                    print("Official run:", episode["difficulty"])
                    summary = play(oracle, episode.get("max_steps", 150))
                    print(summary)
                    if summary.get("campaign_complete"):
                        break
        except OracleError as error:
            raise SystemExit(f"Oracle error: {error}")
    elif args.experiments:
        rows = []
        for seed in range(1, 11):
            sim = Simulation(seed)
            sim.reset()
            rows.append(play(sim, sim.max_steps))
            print(rows[-1])
        with open("results.csv", "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
        print(f"Total found: {sum(r['found'] for r in rows)}/{sum(r['total'] for r in rows)}, "
              f"agents lost: {sum(r['agents_lost'] for r in rows)}/30")
    else:
        sim = Simulation(args.seed)
        sim.reset()
        viewer.start(sim)
        time.sleep(1.5)
        print(play(sim, sim.max_steps, delay=0.05))
        input("Press Enter to close...")


if __name__ == "__main__":
    main()
