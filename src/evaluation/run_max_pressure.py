import csv
import os
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import traci
import sumo


ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "configs" / "simulation.sumocfg"
OUT = ROOT / "outputs" / "baseline"
OUT.mkdir(parents=True, exist_ok=True)

SUMO = Path(sumo.SUMO_HOME) / "bin" / "sumo.exe"
SUMO_SEED = int(os.environ.get("SUMO_SEED", "42"))
TRIPINFO = OUT / "tripinfo_max_pressure.xml"
JSON_OUT = OUT / "metrics_max_pressure.json"
CSV_OUT = OUT / "metrics_max_pressure.csv"

DECISION_INTERVAL = 5
MIN_GREEN_STEPS = 10
EXPECTED_VEHICLES = 500


def get_current_logic(tls_id):
    """Return the active traffic-light program logic."""
    programs = traci.trafficlight.getAllProgramLogics(tls_id)
    current_program = traci.trafficlight.getProgram(tls_id)

    logic = next(
        (p for p in programs if p.programID == current_program),
        None,
    )

    if logic is None:
        raise RuntimeError(
            f"No active traffic-light program found for {tls_id}"
        )

    return logic


def phase_score(tls_id, phase_index):
    """Estimate pressure for movements served by a green phase."""
    logic = get_current_logic(tls_id)
    phase = logic.phases[phase_index]
    state = phase.state
    links = traci.trafficlight.getControlledLinks(tls_id)

    score = 0.0

    for i, signal in enumerate(state):
        if signal not in ("G", "g") or i >= len(links):
            continue

        for connection in links[i]:
            if len(connection) < 2:
                continue

            incoming, outgoing = connection[0], connection[1]
            outgoing_edge = traci.lane.getEdgeID(outgoing)

            # Count stopped vehicles intending this movement.
            demand = 0

            for veh_id in traci.lane.getLastStepVehicleIDs(incoming):
                if traci.vehicle.getSpeed(veh_id) >= 0.1:
                    continue

                route = traci.vehicle.getRoute(veh_id)
                route_index = traci.vehicle.getRouteIndex(veh_id)

                if (
                    route_index + 1 < len(route)
                    and route[route_index + 1] == outgoing_edge
                ):
                    demand += 1

            downstream_queue = (
                traci.lane.getLastStepHaltingNumber(outgoing)
            )

            score += demand - downstream_queue

    return score


def main():
    command = [
        str(SUMO),
        "-c",
        str(CONFIG),
        "--tripinfo-output",
        str(TRIPINFO),
        "--no-step-log",
        "true",
        "--duration-log.disable",
        "true",
        "--seed",
        str(SUMO_SEED),
    ]

    departed = set()
    queue_samples = []
    tls_ids = []

    last_switch = {}
    steps = 0

    # Controller diagnostics.
    switch_requests = 0
    phase_transition_count = 0
    requested_targets = {}
    successful_target_transitions = 0
    pending_targets = {}

    try:
        traci.start(command)
        tls_ids = sorted(traci.trafficlight.getIDList())

        phase_options = {}

        for tls_id in tls_ids:
            logic = get_current_logic(tls_id)

            phase_options[tls_id] = [
                i
                for i, phase in enumerate(logic.phases)
                if (
                    any(c in ("G", "g") for c in phase.state)
                    and not any(c in ("y", "Y") for c in phase.state)
                )
            ]

            last_switch[tls_id] = 0
            pending_targets[tls_id] = None
            requested_targets[tls_id] = 0

        previous_phases = {
            tls_id: traci.trafficlight.getPhase(tls_id)
            for tls_id in tls_ids
        }

        while traci.simulation.getMinExpectedNumber() > 0:
            traci.simulationStep()
            steps += 1

            departed.update(traci.simulation.getDepartedIDList())

            # Track actual phase changes, including yellow transitions.
            for tls_id in tls_ids:
                current_phase = traci.trafficlight.getPhase(tls_id)

                if current_phase != previous_phases[tls_id]:
                    phase_transition_count += 1

                    target = pending_targets[tls_id]

                    if target is not None and current_phase == target:
                        successful_target_transitions += 1
                        pending_targets[tls_id] = None

                    previous_phases[tls_id] = current_phase

            # Re-evaluate traffic pressure at fixed intervals.
            if steps % DECISION_INTERVAL == 0:
                for tls_id in tls_ids:
                    current = traci.trafficlight.getPhase(tls_id)
                    options = phase_options[tls_id]

                    # Never issue a new decision during yellow.
                    if current not in options:
                        continue

                    # Enforce the minimum green interval.
                    if steps - last_switch[tls_id] < MIN_GREEN_STEPS:
                        continue

                    scores = {
                        phase: phase_score(tls_id, phase)
                        for phase in options
                    }

                    best = max(scores, key=scores.get)

                    if (
                        best != current
                        and scores[best] > scores[current]
                    ):
                        # Request a switch and let SUMO execute the
                        # existing yellow transition before the next green.
                        switch_requests += 1
                        requested_targets[tls_id] += 1
                        pending_targets[tls_id] = best

                        traci.trafficlight.setPhaseDuration(
                            tls_id, 0.1
                        )

                        last_switch[tls_id] = steps

            # Sample total halting vehicles on controlled lanes.
            incoming_lanes = set()

            for tls_id in tls_ids:
                incoming_lanes.update(
                    traci.trafficlight.getControlledLanes(tls_id)
                )

            queue_samples.append(
                sum(
                    traci.lane.getLastStepHaltingNumber(lane)
                    for lane in incoming_lanes
                )
            )

    finally:
        if traci.isLoaded():
            traci.close()

    if not TRIPINFO.exists():
        raise FileNotFoundError(
            f"SUMO trip information was not created: {TRIPINFO}"
        )

    trips = ET.parse(TRIPINFO).getroot().findall("tripinfo")

    durations = [
        float(trip.get("duration", 0))
        for trip in trips
    ]

    waiting = [
        float(trip.get("waitingTime", 0))
        for trip in trips
    ]

    time_loss = [
        float(trip.get("timeLoss", 0))
        for trip in trips
    ]

    arrived_count = len(trips)

    metrics = {
        "controller": "Max-Pressure heuristic",
        "seed": SUMO_SEED,
        "simulation_steps": steps,
        "traffic_lights": len(tls_ids),
        "vehicles_departed": len(departed),
        "vehicles_arrived": arrived_count,
        "expected_vehicles": EXPECTED_VEHICLES,
        "completion_rate": round(
            arrived_count / EXPECTED_VEHICLES, 4
        ),
        "mean_trip_duration_s": (
            round(sum(durations) / len(durations), 3)
            if durations else None
        ),
        "mean_waiting_time_s": (
            round(sum(waiting) / len(waiting), 3)
            if waiting else None
        ),
        "mean_time_loss_s": (
            round(sum(time_loss) / len(time_loss), 3)
            if time_loss else None
        ),
        "mean_sampled_queue_length": (
            round(sum(queue_samples) / len(queue_samples), 3)
            if queue_samples else None
        ),
        "max_sampled_queue_length": max(
            queue_samples, default=0
        ),
        "decision_interval_steps": DECISION_INTERVAL,
        "minimum_green_steps": MIN_GREEN_STEPS,
        "switch_requests": switch_requests,
        "phase_transition_count": phase_transition_count,
        "successful_target_transitions": (
            successful_target_transitions
        ),
        "tripinfo_file": str(TRIPINFO.relative_to(ROOT)),
    }

    JSON_OUT.write_text(
        json.dumps(metrics, indent=2),
        encoding="utf-8",
    )

    with CSV_OUT.open(
        "w", newline="", encoding="utf-8"
    ) as file:
        writer = csv.DictWriter(
            file, fieldnames=metrics.keys()
        )
        writer.writeheader()
        writer.writerow(metrics)

    print(json.dumps(metrics, indent=2))
    print(f"\nSaved: {JSON_OUT}")
    print(f"Saved: {CSV_OUT}")


if __name__ == "__main__":
    main()
