from pathlib import Path
import csv
import json
import os
import random
import sys
import xml.etree.ElementTree as ET

import sumo
import traci

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "configs" / "simulation.sumocfg"
SUMO = Path(sumo.SUMO_HOME) / "bin" / "sumo.exe"
OUT_ROOT = ROOT / "outputs" / "q_learning_v2"
TABLE_PATH = OUT_ROOT / "q_table.json"
FROZEN_TABLE_PATH = ROOT / "results" / "q_table_v2_frozen.json"

INTERVAL = 5
MIN_GREEN = 10
EXPECTED_VEHICLES = 500
ALPHA = 0.15
GAMMA = 0.90
EPSILON_START = 0.30
SEEDS = [11, 22, 33, 44, 55, 66, 77, 88, 101, 202]
def active_logic(tls):
    program = traci.trafficlight.getProgram(tls)
    for logic in traci.trafficlight.getAllProgramLogics(tls):
        if logic.programID == program:
            return logic
    raise RuntimeError(f"No active signal program for {tls}")


def get_state(tls, lanes, green):
    queues = [
        traci.lane.getLastStepHaltingNumber(lane)
        for lane in sorted(lanes[tls])
    ]
    total = sum(queues)
    maximum = max(queues, default=0)
    congested = sum(q >= 3 for q in queues)

    total_bin = 0 if total < 4 else 1 if total < 10 else 2
    max_bin = 0 if maximum < 2 else 1 if maximum < 5 else 2
    congestion_bin = 0 if congested == 0 else 1 if congested <= 2 else 2

    state = f"{green}|{total_bin}|{max_bin}|{congestion_bin}"
    return state, total, maximum

def q_values(table, tls, state, actions):
    key = f"{tls}|{state}"
    values = table.setdefault(key, {})
    for action in actions:
        values.setdefault(str(action), 0.0)
    return values


def choose_action(table, tls, state, actions, epsilon, rng):
    values = q_values(table, tls, state, actions)
    if rng.random() < epsilon:
        return rng.choice(actions)
    best = max(values[str(a)] for a in actions)
    candidates = [a for a in actions if values[str(a)] == best]
    return rng.choice(candidates)


def update_q(table, tls, state, action, reward, next_state,
             actions, terminal=False):
    current = q_values(table, tls, state, actions)
    next_values = q_values(table, tls, next_state, actions)
    future = 0.0 if terminal else max(
        next_values[str(a)] for a in actions
    )
    old = current[str(action)]
    current[str(action)] = old + ALPHA * (
        reward + GAMMA * future - old
    )


def run_episode(seed, mode, table, epsilon):
    rng = random.Random(seed)
    out = OUT_ROOT / mode / f"seed_{seed}"
    out.mkdir(parents=True, exist_ok=True)
    tripinfo = out / "tripinfo.xml"
    log = out / "sumo.log"

    command = [
        str(SUMO), "-c", str(CONFIG),
        "--seed", str(seed),
        "--tripinfo-output", str(tripinfo),
        "--log", str(log),
        "--no-step-log", "true",
        "--duration-log.disable", "true",
    ]

    departed = set()
    queue_samples = []
    steps = 0
    switch_requests = 0
    successful = 0
    tls_ids = []
    pending = {}
    previous_phase = {}
    last_green = {}
    previous_decision = {}

    try:
        traci.start(command)
        tls_ids = sorted(traci.trafficlight.getIDList())

        lanes = {
            tls: set(traci.trafficlight.getControlledLanes(tls))
            for tls in tls_ids
        }
        options = {}

        for tls in tls_ids:
            logic = active_logic(tls)
            options[tls] = [
                i for i, phase in enumerate(logic.phases)
                if any(c in "Gg" for c in phase.state)
                and not any(c in "yY" for c in phase.state)
            ]
            if not options[tls]:
                raise RuntimeError(f"No green phases found for {tls}")

            previous_phase[tls] = traci.trafficlight.getPhase(tls)
            last_green[tls] = 0
            pending[tls] = None

        while traci.simulation.getMinExpectedNumber() > 0:
            traci.simulationStep()
            steps += 1
            departed.update(traci.simulation.getDepartedIDList())

            for tls in tls_ids:
                phase = traci.trafficlight.getPhase(tls)
                if phase != previous_phase[tls]:
                    if pending[tls] is not None and phase == pending[tls]:
                        successful += 1
                        pending[tls] = None
                        last_green[tls] = steps
                    previous_phase[tls] = phase

            queue_samples.append(sum(
                traci.lane.getLastStepHaltingNumber(lane)
                for lane_set in lanes.values()
                for lane in lane_set
            ))

            if steps % INTERVAL != 0:
                continue

            for tls in tls_ids:
                current = traci.trafficlight.getPhase(tls)
                actions = options[tls]

                if current not in actions or pending[tls] is not None:
                    continue
                if steps - last_green[tls] < MIN_GREEN:
                    continue

                state, queue, maximum = get_state(tls, lanes, current)
                old = previous_decision.get(tls)

                if old is not None:
                    old_state, old_action, old_queue = old
                    reward = (old_queue - queue) - 0.25 * queue - 0.10 * maximum
                    update_q(
                        table, tls, old_state, old_action,
                        reward, state, actions
                    )

                action = choose_action(
                    table, tls, state, actions, epsilon, rng
                )
                previous_decision[tls] = (state, action, queue)

                if action != current:
                    pending[tls] = action
                    switch_requests += 1
                    # End the current phase early; SUMO still executes
                    # the configured transition phases.
                    traci.trafficlight.setPhaseDuration(tls, 0.1)

    finally:
        if traci.isLoaded():
            traci.close()

    if not tripinfo.exists():
        raise FileNotFoundError(f"Missing tripinfo: {tripinfo}")

    trips = ET.parse(tripinfo).getroot().findall("tripinfo")
    durations = [float(t.get("duration", 0)) for t in trips]
    waiting = [float(t.get("waitingTime", 0)) for t in trips]
    losses = [float(t.get("timeLoss", 0)) for t in trips]
    log_text = log.read_text(encoding="utf-8", errors="replace") if log.exists() else ""

    result = {
        "controller": "Tabular Q-learning traffic signal controller",
        "mode": mode,
        "seed": seed,
        "simulation_steps": steps,
        "traffic_lights": len(tls_ids),
        "vehicles_departed": len(departed),
        "vehicles_arrived": len(trips),
        "completion_rate": round(len(trips) / EXPECTED_VEHICLES, 4),
        "mean_trip_duration_s": round(sum(durations) / len(durations), 3) if durations else None,
        "mean_waiting_time_s": round(sum(waiting) / len(waiting), 3) if waiting else None,
        "mean_time_loss_s": round(sum(losses) / len(losses), 3) if losses else None,
        "mean_sampled_queue_length": round(sum(queue_samples) / len(queue_samples), 3) if queue_samples else None,
        "switch_requests": switch_requests,
        "successful_target_transitions": successful,
        "pending_targets_at_end": {k: v for k, v in pending.items() if v is not None},
        "teleport_warning_count": sum("Teleporting vehicle" in line for line in log_text.splitlines()),
        "epsilon": epsilon,
    }

    (out / "metrics.json").write_text(
        json.dumps(result, indent=2), encoding="utf-8"
    )
    print(json.dumps(result, indent=2))
    return result


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in {"train", "evaluate"}:
        print("Usage: python src/evaluation/run_q_learning.py train [episodes]")
        print("   or: python src/evaluation/run_q_learning.py evaluate [seed ...]")
        raise SystemExit(2)

    mode = sys.argv[1]
    table = {}
    if mode == "evaluate":
        # Prefer a locally trained table; otherwise use the versioned policy.
        if TABLE_PATH.exists():
            table_path = TABLE_PATH
        elif FROZEN_TABLE_PATH.exists():
            table_path = FROZEN_TABLE_PATH
        else:
            raise FileNotFoundError(
                "No Q-table found. Train a policy or restore "
                "results/q_table_v2_frozen.json."
            )
        table = json.loads(table_path.read_text(encoding="utf-8"))
        seeds = [int(x) for x in sys.argv[2:]] or [42]
        if len(set(seeds)) != len(seeds):
            raise ValueError("Evaluation seeds must be unique")
        results = []
        for seed in seeds:
            print(f"\\nEvaluating frozen Q-table; seed={seed}; epsilon=0.0")
            results.append(run_episode(seed, "evaluation", table, 0.0))
    else:
        episodes = int(sys.argv[2]) if len(sys.argv) > 2 else 5
        if episodes < 1:
            raise ValueError("episodes must be at least 1")
        results = []
        for index in range(episodes):
            seed = SEEDS[index % len(SEEDS)]
            epsilon = EPSILON_START * (0.8 ** index)
            print(f"\nTraining episode {index + 1}/{episodes}; seed={seed}; epsilon={epsilon:.3f}")
            results.append(run_episode(seed, "training", table, epsilon))
            OUT_ROOT.mkdir(parents=True, exist_ok=True)
            TABLE_PATH.write_text(
                json.dumps(table, indent=2), encoding="utf-8"
            )

    if results:
        if mode == "evaluate" and len(sys.argv) > 2:
            summary_path = OUT_ROOT / "evaluate_multiseed_summary.csv"
        else:
            summary_path = OUT_ROOT / f"{mode}_summary.csv"
        with summary_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(results[0].keys()))
            writer.writeheader()
            writer.writerows(results)
        print(f"\nSaved summary: {summary_path}")
    if mode == "train":
        print(f"Saved Q-table: {TABLE_PATH}")


if __name__ == "__main__":
    main()
