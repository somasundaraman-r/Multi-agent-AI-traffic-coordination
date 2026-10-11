import csv
import os
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import traci
import sumo


ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "configs" / "simulation.sumocfg"
SUMO = Path(sumo.SUMO_HOME) / "bin" / "sumo.exe"

SUMO_SEED = int(os.environ.get("SUMO_SEED", "42"))
OUT = ROOT / "outputs" / "max_pressure_v3_normalized" / f"seed_{SUMO_SEED}"
OUT.mkdir(parents=True, exist_ok=True)

TRIPINFO = OUT / "tripinfo.xml"
SUMO_LOG = OUT / "sumo.log"
JSON_OUT = OUT / "metrics.json"
CSV_OUT = OUT / "metrics.csv"

DECISION_INTERVAL = 5
MIN_GREEN_STEPS = 10
EXPECTED_VEHICLES = 500


def get_current_logic(tls_id):
    programs = traci.trafficlight.getAllProgramLogics(tls_id)
    current_program = traci.trafficlight.getProgram(tls_id)

    logic = next(
        (p for p in programs if p.programID == current_program),
        None,
    )

    if logic is None:
        raise RuntimeError(f"No active program found for {tls_id}")

    return logic


def get_unique_movements(tls_id):
    """Return unique incoming/outgoing lane movements for a signal."""
    links = traci.trafficlight.getControlledLinks(tls_id)
    movements = set()

    for signal_links in links:
        for connection in signal_links:
            if len(connection) >= 2:
                movements.add((connection[0], connection[1]))

    return movements


def movement_demand(incoming_lane, outgoing_lane):
    """Count halted vehicles intending this particular movement."""
    outgoing_edge = traci.lane.getEdgeID(outgoing_lane)
    demand = 0

    for vehicle_id in traci.lane.getLastStepVehicleIDs(incoming_lane):
        if traci.vehicle.getSpeed(vehicle_id) >= 0.1:
            continue

        route = traci.vehicle.getRoute(vehicle_id)
        route_index = traci.vehicle.getRouteIndex(vehicle_id)

        if route_index + 1 < len(route):
            if route[route_index + 1] == outgoing_edge:
                demand += 1

    return demand


def phase_score(tls_id, phase_index, downstream_shares):
    """
    Movement-based queue-pressure heuristic.

    Each unique green movement contributes its movement-specific
    stopped demand minus a share of the outgoing lane's queue.
    The outgoing queue is divided among distinct incoming lanes
    that connect to that outgoing lane at this intersection.
    """
    logic = get_current_logic(tls_id)
    phase = logic.phases[phase_index]
    links = traci.trafficlight.getControlledLinks(tls_id)

    green_movements = set()

    for signal_index, signal in enumerate(phase.state):
        if signal not in ("G", "g") or signal_index >= len(links):
            continue

        for connection in links[signal_index]:
            if len(connection) >= 2:
                green_movements.add((connection[0], connection[1]))

    score = 0.0

    for incoming_lane, outgoing_lane in green_movements:
        demand = movement_demand(incoming_lane, outgoing_lane)
        downstream_queue = traci.lane.getLastStepHaltingNumber(
            outgoing_lane
        )
        share = downstream_shares.get(outgoing_lane, 1)

        score += demand - (downstream_queue / max(share, 1))

    return score / len(green_movements) if green_movements else 0.0


def main():
    command = [
        str(SUMO),
        "-c", str(CONFIG),
        "--tripinfo-output", str(TRIPINFO),
        "--log", str(SUMO_LOG),
        "--no-step-log", "true",
        "--duration-log.disable", "true",
        "--seed", str(SUMO_SEED),
    ]

    departed = set()
    queue_samples = []
    steps = 0
    tls_ids = []

    last_green_start = {}
    previous_phases = {}
    pending_targets = {}

    switch_requests = 0
    phase_transition_count = 0
    successful_target_transitions = 0

    try:
        traci.start(command)
        tls_ids = sorted(traci.trafficlight.getIDList())

        phase_options = {}
        downstream_shares = {}

        for tls_id in tls_ids:
            logic = get_current_logic(tls_id)

            phase_options[tls_id] = [
                i for i, phase in enumerate(logic.phases)
                if (
                    any(c in ("G", "g") for c in phase.state)
                    and not any(c in ("y", "Y") for c in phase.state)
                )
            ]

            movements = get_unique_movements(tls_id)
            incoming_by_outgoing = {}

            for incoming, outgoing in movements:
                incoming_by_outgoing.setdefault(outgoing, set()).add(
                    incoming
                )

            for outgoing, incoming_lanes in incoming_by_outgoing.items():
                downstream_shares[outgoing] = len(incoming_lanes)

            current = traci.trafficlight.getPhase(tls_id)
            previous_phases[tls_id] = current
            last_green_start[tls_id] = 0
            pending_targets[tls_id] = None

        while traci.simulation.getMinExpectedNumber() > 0:
            traci.simulationStep()
            steps += 1
            departed.update(traci.simulation.getDepartedIDList())

            # Record actual transitions and detect arrival at target greens.
            for tls_id in tls_ids:
                current = traci.trafficlight.getPhase(tls_id)

                if current != previous_phases[tls_id]:
                    phase_transition_count += 1
                    target = pending_targets[tls_id]

                    if target is not None and current == target:
                        successful_target_transitions += 1
                        pending_targets[tls_id] = None

                    # Reset the minimum-green timer whenever any valid
                    # green phase is entered, including natural transitions.
                    if current in phase_options[tls_id]:
                        last_green_start[tls_id] = steps

                    previous_phases[tls_id] = current

            if steps % DECISION_INTERVAL == 0:
                for tls_id in tls_ids:
                    current = traci.trafficlight.getPhase(tls_id)
                    options = phase_options[tls_id]

                    # Never make a new decision during yellow or while
                    # a previously requested transition is still pending.
                    if current not in options:
                        continue
                    if pending_targets[tls_id] is not None:
                        continue
                    if steps - last_green_start[tls_id] < MIN_GREEN_STEPS:
                        continue

                    scores = {
                        phase: phase_score(
                            tls_id, phase, downstream_shares
                        )
                        for phase in options
                    }

                    best = max(scores, key=scores.get)

                    if best != current and scores[best] > scores[current]:
                        pending_targets[tls_id] = best
                        switch_requests += 1

                        # Keep SUMO's existing yellow clearance phase.
                        traci.trafficlight.setPhaseDuration(tls_id, 0.1)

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
        raise FileNotFoundError(f"Missing tripinfo output: {TRIPINFO}")

    trips = ET.parse(TRIPINFO).getroot().findall("tripinfo")

    durations = [float(t.get("duration", 0)) for t in trips]
    waiting = [float(t.get("waitingTime", 0)) for t in trips]
    time_loss = [float(t.get("timeLoss", 0)) for t in trips]

    log_text = SUMO_LOG.read_text(
        encoding="utf-8", errors="replace"
    ) if SUMO_LOG.exists() else ""

    teleport_count = sum(
        1 for line in log_text.splitlines()
        if "Teleporting vehicle" in line
    )

    arrived = len(trips)

    metrics = {
        "controller": "Movement-pressure heuristic V2",
        "seed": SUMO_SEED,
        "simulation_steps": steps,
        "traffic_lights": len(tls_ids),
        "vehicles_departed": len(departed),
        "vehicles_arrived": arrived,
        "expected_vehicles": EXPECTED_VEHICLES,
        "completion_rate": round(arrived / EXPECTED_VEHICLES, 4),
        "mean_trip_duration_s": round(sum(durations) / len(durations), 3) if durations else None,
        "mean_waiting_time_s": round(sum(waiting) / len(waiting), 3) if waiting else None,
        "mean_time_loss_s": round(sum(time_loss) / len(time_loss), 3) if time_loss else None,
        "mean_sampled_queue_length": round(sum(queue_samples) / len(queue_samples), 3) if queue_samples else None,
        "max_sampled_queue_length": max(queue_samples, default=0),
        "decision_interval_steps": DECISION_INTERVAL,
        "minimum_green_steps": MIN_GREEN_STEPS,
        "switch_requests": switch_requests,
        "phase_transition_count": phase_transition_count,
        "successful_target_transitions": successful_target_transitions,
        "pending_targets_at_end": {
            tls: target for tls, target in pending_targets.items()
            if target is not None
        },
        "teleport_warning_count": teleport_count,
        "tripinfo_file": str(TRIPINFO.relative_to(ROOT)),
        "sumo_log_file": str(SUMO_LOG.relative_to(ROOT)),
    }

    JSON_OUT.write_text(json.dumps(metrics, indent=2), encoding="utf-8")

    with CSV_OUT.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=metrics.keys())
        writer.writeheader()
        writer.writerow(metrics)

    print(json.dumps(metrics, indent=2))
    print(f"\nSaved: {JSON_OUT}")
    print(f"Saved: {CSV_OUT}")


if __name__ == "__main__":
    main()
