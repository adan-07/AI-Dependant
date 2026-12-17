"""Sab hisse yahan jurte hain.
  python run.py                 hamari simulation, 3D view ke saath
  python run.py --experiments   10 alag maps, results.csv banata hai
  python run.py --mode oracle   sir ka official run (soch samajh kar!)
"""
import argparse
import csv
import time

from abdullah_unknown_world import Action, OracleClient, OracleError
from abdullah_unknown_world.config import load_config

from agents.movement import next_position
from agents.sensors import Tracker
from agents.teamwork import Team
from simulation.world import Simulation
from simulation import viewer

STEP = 4.0  # aik step mein agent kitna chalta hai


def play(world, max_steps, delay=0.0):
    agents = world.register_agents(3)
    ids = [a.agent_id for a in agents]
    obs = {o.agent_id: o for o in world.step(observe_agent_ids=ids).observations}
    shared = Tracker()  # teeno agents ke signals aik jagah jama hote hain
    trackers = {i: shared for i in ids}
    found_steps = []
    team = Team(obs[ids[0]].world_dimensions)
    obstacles = {}  # sab agents ka mushtarka naqsha
    reported = []

    for _ in range(max_steps):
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
                reply = world.report_discovery(agent_id, guess)
                if reply.get("accepted"):
                    found_steps.append(o.timestamp)
                    print(f"Step {o.timestamp}: cheez mil gayi", [round(v, 1) for v in guess])
                tracker.mark_reported(guess)
                guess = None
            goal = team.escape(o.own_position, o.threat_signals)
            if goal is None and o.sensor_readings:
                best = max(o.sensor_readings, key=lambda r: r.signal_strength)
                d = best.estimated_direction
                if not any(tracker._ray_distance(o.own_position, d, p) < 3 for p in reported):
                    # thora side se jao taake signal do zaviyon se mile
                    side = (-d[2], 0, d[0])
                    goal = guess or tuple(
                        min(o.world_dimensions[i], max(0, o.own_position[i] + d[i] * 5 + side[i] * 3))
                        for i in range(3)
                    )
            goal = goal or team.goal(agent_id, o.own_position, walls)
            position = next_position(o.own_position, goal, walls, o.world_dimensions, STEP)
            actions.append(Action(agent_id, position, o.timestamp + 1))
        if not actions:
            break
        result = world.step(actions, observe_agent_ids=[a.agent_id for a in actions])
        obs.update((o.agent_id, o) for o in result.observations)
        time.sleep(delay)
    summary = dict(world.finish())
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
            raise SystemExit("Pehle config.yaml mein sir ki details likhein.")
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
        print(f"Total mili: {sum(r['found'] for r in rows)}/{sum(r['total'] for r in rows)}, "
              f"agents lost: {sum(r['agents_lost'] for r in rows)}/30")
    else:
        sim = Simulation(args.seed)
        sim.reset()
        viewer.start(sim)
        time.sleep(1.5)
        print(play(sim, sim.max_steps, delay=0.05))
        input("Band karne ke liye Enter dabayein...")


if __name__ == "__main__":
    main()
