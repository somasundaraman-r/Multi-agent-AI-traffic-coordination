import csv

import json

import os

from pathlib import Path

import xml.etree.ElementTree as ET



import sumo

import traci





ROOT = Path(__file__).resolve().parents[2]

CONFIG = ROOT / "configs" / "simulation.sumocfg"

SUMO = Path(sumo.SUMO_HOME) / "bin" / "sumo.exe"



SEED = int(os.environ.get("SUMO_SEED", "42"))
COORDINATION_WEIGHT = float(os.environ.get("COORDINATION_WEIGHT", "8"))
SWEEP_ROOT = ROOT / "outputs" / "coordination_weight_sweep"
OUT = SWEEP_ROOT / f"weight_{COORDINATION_WEIGHT:g}" / f"seed_{SEED}"

if OUT.exists() and any(OUT.iterdir()):
    raise FileExistsError(
        f"Refusing to overwrite existing run output: {OUT}"
    )

OUT.mkdir(parents=True, exist_ok=True)



TRIPINFO = OUT / "tripinfo.xml"

SUMO_LOG = OUT / "sumo.log"

JSON_OUT = OUT / "metrics.json"

CSV_OUT = OUT / "metrics.csv"



DECISION_INTERVAL = 5

MIN_GREEN_STEPS = 10

EXPECTED_VEHICLES = 500



# Experimental coordination parameters.

# COORDINATION_WEIGHT is configured from the environment above.

CONGESTION_THRESHOLD = 0.20

VEHICLE_SPACING_METERS = 7.5





def get_current_logic(tls_id):

    program = traci.trafficlight.getProgram(tls_id)



    for logic in traci.trafficlight.getAllProgramLogics(tls_id):

        if logic.programID == program:

            return logic



    raise RuntimeError(f"No active traffic-light program for {tls_id}")





def get_unique_movements(tls_id):

    movements = set()



    for signal_links in traci.trafficlight.getControlledLinks(tls_id):

        for connection in signal_links:

            if len(connection) >= 2:

                movements.add((connection[0], connection[1]))



    return movements





def movement_demand(incoming_lane, outgoing_lane):

    outgoing_edge = traci.lane.getEdgeID(outgoing_lane)

    demand = 0



    for vehicle_id in traci.lane.getLastStepVehicleIDs(incoming_lane):

        if traci.vehicle.getSpeed(vehicle_id) >= 0.1:

            continue



        route = traci.vehicle.getRoute(vehicle_id)

        route_index = traci.vehicle.getRouteIndex(vehicle_id)



        if (

            route_index + 1 < len(route)

            and route[route_index + 1] == outgoing_edge

        ):

            demand += 1



    return demand






def coordination_demand(incoming_lane, outgoing_lane):
    """Count all vehicles routed toward the specified outgoing edge."""
    outgoing_edge = traci.lane.getEdgeID(outgoing_lane)
    demand = 0

    for vehicle_id in traci.lane.getLastStepVehicleIDs(incoming_lane):
        route = traci.vehicle.getRoute(vehicle_id)
        route_index = traci.vehicle.getRouteIndex(vehicle_id)

        if (
            route_index + 1 < len(route)
            and route[route_index + 1] == outgoing_edge
        ):
            demand += 1

    return demand

def lane_capacity(lane_id):

    length = traci.lane.getLength(lane_id)

    return max(length / VEHICLE_SPACING_METERS, 1.0)





def publish_agent_messages(tls_ids, controlled_lanes):

    """

    Build one shared observation snapshot.



    Each agent publishes its incoming-lane queues and an

    intersection congestion index. Other agents can read this

    snapshot when evaluating movements into that intersection.

    """

    messages = {}



    for tls_id in tls_ids:

        lane_queues = {}

        total_queue = 0

        total_capacity = 0.0



        for lane_id in controlled_lanes[tls_id]:

            queue = traci.lane.getLastStepHaltingNumber(lane_id)

            capacity = lane_capacity(lane_id)



            lane_queues[lane_id] = queue

            total_queue += queue

            total_capacity += capacity



        congestion_index = (

            total_queue / total_capacity

            if total_capacity > 0

            else 0.0

        )



        messages[tls_id] = {

            "lane_queues": lane_queues,

            "congestion_index": congestion_index,

        }



    return messages





def phase_score(
    tls_id, phase_index, messages, lane_owner, links,
    apply_coordination=True, diagnostics=None,
):
    logic = get_current_logic(tls_id)
    phase = logic.phases[phase_index]
    movements = set()

    for signal_index, signal in enumerate(phase.state):
        if signal not in ("G", "g") or signal_index >= len(links):
            continue
        for connection in links[signal_index]:
            if len(connection) >= 2:
                movements.add((connection[0], connection[1]))

    score = 0.0
    downstream_demand = {}

    for incoming_lane, outgoing_lane in movements:
        demand = movement_demand(incoming_lane, outgoing_lane)
        downstream_tls = lane_owner.get(outgoing_lane)

        if apply_coordination and (
            downstream_tls is not None and downstream_tls != tls_id
        ):
            coordination_flow = coordination_demand(
                incoming_lane, outgoing_lane
            )
            downstream_demand[outgoing_lane] = (
                downstream_demand.get(outgoing_lane, 0)
                + coordination_flow
            )

        queue = traci.lane.getLastStepHaltingNumber(outgoing_lane)
        score += demand - queue

    if apply_coordination:
        for lane, demand in downstream_demand.items():
            if demand <= 0:
                continue
            owner = lane_owner[lane]
            queue = messages[owner]["lane_queues"].get(
                lane, traci.lane.getLastStepHaltingNumber(lane)
            )
            capacity = lane_capacity(lane)
            excess = max(0.0, queue / capacity - CONGESTION_THRESHOLD)
            penalty = COORDINATION_WEIGHT * excess * demand
            score -= penalty

            if diagnostics is not None and penalty > 0:
                diagnostics["penalty_events"] += 1
                diagnostics["penalty_total"] += penalty
                diagnostics["max_penalty"] = max(
                    diagnostics["max_penalty"], penalty
                )

    return score

def main():

    command = [

        str(SUMO),

        "-c", str(CONFIG),

        "--tripinfo-output", str(TRIPINFO),

        "--log", str(SUMO_LOG),

        "--no-step-log", "true",

        "--duration-log.disable", "true",

        "--seed", str(SEED),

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

    message_rounds = 0

    coordination_penalty_events = 0

    max_coordination_penalty = 0.0

    max_phase_score_reduction = 0.0

    coordination_penalty_total = 0.0

    max_congestion_index = 0.0

    congested_agent_observations = 0

    max_shared_lane_congestion_ratio = 0.0

    shared_lane_observations_above_threshold = 0

    coordination_decision_comparisons = 0

    coordination_changed_decisions = 0

    decision_score_records = []



    try:

        traci.start(command)

        tls_ids = sorted(traci.trafficlight.getIDList())



        controlled_lanes = {

            tls_id: set(

                traci.trafficlight.getControlledLanes(tls_id)

            )

            for tls_id in tls_ids

        }



        # Map each controlled lane to the agent responsible for it.

        lane_owner = {}



        for tls_id in tls_ids:

            for lane_id in controlled_lanes[tls_id]:

                lane_owner[lane_id] = tls_id



        phase_options = {}

        controlled_links = {}



        for tls_id in tls_ids:

            logic = get_current_logic(tls_id)



            phase_options[tls_id] = [

                index

                for index, phase in enumerate(logic.phases)

                if (

                    any(c in ("G", "g") for c in phase.state)

                    and not any(c in ("y", "Y") for c in phase.state)

                )

            ]



            controlled_links[tls_id] = (

                traci.trafficlight.getControlledLinks(tls_id)

            )



            current = traci.trafficlight.getPhase(tls_id)

            previous_phases[tls_id] = current

            last_green_start[tls_id] = 0

            pending_targets[tls_id] = None



        shared_downstream_lanes = set()



        for tls_id in tls_ids:

            for signal_links in controlled_links[tls_id]:

                for connection in signal_links:

                    if len(connection) < 2:

                        continue



                    outgoing_lane = connection[1]

                    downstream_tls = lane_owner.get(outgoing_lane)



                    if (

                        downstream_tls is not None

                        and downstream_tls != tls_id

                    ):

                        shared_downstream_lanes.add(outgoing_lane)



        print("Agents:", tls_ids)

        print("Lane-owner mapping created:", len(lane_owner), "lanes")

        print(

            "Cross-agent downstream lanes:",

            sorted(shared_downstream_lanes),

        )



        while traci.simulation.getMinExpectedNumber() > 0:

            traci.simulationStep()

            steps += 1



            departed.update(traci.simulation.getDepartedIDList())



            # Track real phase transitions and requested target arrivals.

            for tls_id in tls_ids:

                current = traci.trafficlight.getPhase(tls_id)



                if current != previous_phases[tls_id]:

                    phase_transition_count += 1

                    target = pending_targets[tls_id]



                    if target is not None and current == target:

                        successful_target_transitions += 1

                        pending_targets[tls_id] = None

                        last_green_start[tls_id] = steps



                    previous_phases[tls_id] = current



            if steps % DECISION_INTERVAL == 0:

                # All agents read the same observation snapshot during

                # this round, avoiding order-dependent message updates.

                messages = publish_agent_messages(

                    tls_ids,

                    controlled_lanes,

                )

                message_rounds += 1



                for message in messages.values():

                    congestion = message["congestion_index"]

                    max_congestion_index = max(

                        max_congestion_index, congestion

                    )

                    if congestion > CONGESTION_THRESHOLD:

                        congested_agent_observations += 1



                for lane_id in shared_downstream_lanes:

                    owner = lane_owner[lane_id]

                    queue = messages[owner]["lane_queues"].get(

                        lane_id, 0

                    )

                    ratio = queue / lane_capacity(lane_id)



                    max_shared_lane_congestion_ratio = max(

                        max_shared_lane_congestion_ratio, ratio

                    )



                    if ratio > CONGESTION_THRESHOLD:

                        shared_lane_observations_above_threshold += 1



                for tls_id in tls_ids:

                    current = traci.trafficlight.getPhase(tls_id)

                    options = phase_options[tls_id]



                    if current not in options:

                        continue



                    if pending_targets[tls_id] is not None:

                        continue



                    if (

                        steps - last_green_start[tls_id]

                        < MIN_GREEN_STEPS

                    ):

                        continue



                    base_scores = {

                        phase: phase_score(

                            tls_id,

                            phase,

                            messages,

                            lane_owner,

                            controlled_links[tls_id],

                            apply_coordination=False,

                        )

                        for phase in options

                    }



                    penalty_diagnostics = {

                        "penalty_events": 0,

                        "penalty_total": 0.0,

                        "max_penalty": 0.0,

                    }



                    scores = {

                        phase: phase_score(

                            tls_id,

                            phase,

                            messages,

                            lane_owner,

                            controlled_links[tls_id],

                            apply_coordination=True,

                            diagnostics=penalty_diagnostics,

                        )

                        for phase in options

                    }



                    coordination_penalty_events += penalty_diagnostics["penalty_events"]

                    coordination_penalty_total += penalty_diagnostics["penalty_total"]

                    max_coordination_penalty = max(

                        max_coordination_penalty,

                        penalty_diagnostics["max_penalty"],

                    )



                    base_best = max(base_scores, key=base_scores.get)

                    best = max(scores, key=scores.get)



                    base_ranking = sorted(

                        base_scores.items(),

                        key=lambda item: item[1],

                        reverse=True,

                    )

                    coordinated_ranking = sorted(

                        scores.items(),

                        key=lambda item: item[1],

                        reverse=True,

                    )



                    base_runner_up_score = (

                        base_ranking[1][1] if len(base_ranking) > 1 else None

                    )

                    coordinated_runner_up_score = (

                        coordinated_ranking[1][1]

                        if len(coordinated_ranking) > 1 else None

                    )



                    decision_score_records.append({

                        "step": traci.simulation.getTime(),

                        "traffic_light": tls_id,

                        "current_phase": current,

                        "base_best_phase": base_best,

                        "coordinated_best_phase": best,

                        "base_best_score": base_scores[base_best],

                        "base_runner_up_score": base_runner_up_score,

                        "coordinated_best_score": scores[best],

                        "coordinated_runner_up_score": (

                            coordinated_runner_up_score

                        ),

                        "base_winner_penalty": (

                            base_scores[base_best] - scores[base_best]

                        ),

                        "base_winner_remains_best": (

                            base_best == best

                        ),

                        "base_score_margin": (

                            base_scores[base_best] - base_runner_up_score

                            if base_runner_up_score is not None else None

                        ),

                        "coordinated_score_margin": (

                            scores[best] - coordinated_runner_up_score

                            if coordinated_runner_up_score is not None

                            else None

                        ),

                        "all_base_phase_scores": json.dumps(

                            base_scores, sort_keys=True

                        ),

                        "all_coordinated_phase_scores": json.dumps(

                            scores, sort_keys=True

                        ),

                        "all_phase_penalties": json.dumps(

                            {

                                phase: base_scores[phase] - scores[phase]

                                for phase in options

                            },

                            sort_keys=True,

                        ),

                    })



                    for phase in options:

                        max_phase_score_reduction = max(

                            max_phase_score_reduction,

                            base_scores[phase] - scores[phase],

                        )



                    coordination_decision_comparisons += 1

                    if best != base_best:

                        coordination_changed_decisions += 1



                    if best != current and scores[best] > scores[current]:

                        pending_targets[tls_id] = best

                        switch_requests += 1



                        traci.trafficlight.setPhaseDuration(

                            tls_id, 0.1

                        )



            # Measure queue lengths consistently across controllers.

            all_incoming = set()



            for lanes in controlled_lanes.values():

                all_incoming.update(lanes)



            queue_samples.append(

                sum(

                    traci.lane.getLastStepHaltingNumber(lane)

                    for lane in all_incoming

                )

            )



    finally:

        if traci.isLoaded():

            traci.close()



    if not TRIPINFO.exists():

        raise FileNotFoundError(f"Missing tripinfo: {TRIPINFO}")



    trips = ET.parse(TRIPINFO).getroot().findall("tripinfo")



    durations = [float(t.get("duration", 0)) for t in trips]

    waiting = [float(t.get("waitingTime", 0)) for t in trips]

    time_loss = [float(t.get("timeLoss", 0)) for t in trips]



    log_text = (

        SUMO_LOG.read_text(encoding="utf-8", errors="replace")

        if SUMO_LOG.exists()

        else ""

    )

    teleport_count = sum(

        "Teleporting vehicle" in line

        for line in log_text.splitlines()

    )



    arrived = len(trips)



    metrics = {

        "controller": "Multi-Agent Coordinated Max-Pressure V3",

        "seed": SEED,

        "simulation_steps": steps,

        "traffic_lights": len(tls_ids),

        "agents": len(tls_ids),

        "vehicles_departed": len(departed),

        "vehicles_arrived": arrived,

        "expected_vehicles": EXPECTED_VEHICLES,

        "completion_rate": round(arrived / EXPECTED_VEHICLES, 4),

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

        "max_sampled_queue_length": max(queue_samples, default=0),

        "decision_interval_steps": DECISION_INTERVAL,

        "minimum_green_steps": MIN_GREEN_STEPS,

        "coordination_weight": COORDINATION_WEIGHT,

        "congestion_threshold": CONGESTION_THRESHOLD,

        "max_shared_lane_congestion_ratio": round(

            max_shared_lane_congestion_ratio, 4

        ),

        "shared_lane_observations_above_threshold": (

            shared_lane_observations_above_threshold

        ),

        "coordination_penalty_events": coordination_penalty_events,

        "coordination_penalty_total": round(coordination_penalty_total, 3),

        "max_coordination_penalty": round(max_coordination_penalty, 3),

        "max_phase_score_reduction": round(max_phase_score_reduction, 3),

        "coordination_decision_comparisons": (

            coordination_decision_comparisons

        ),

        "coordination_changed_decisions": (

            coordination_changed_decisions

        ),

        "message_rounds": message_rounds,

        "max_congestion_index": round(max_congestion_index, 4),

        "congested_agent_observations": congested_agent_observations,

        "switch_requests": switch_requests,

        "phase_transition_count": phase_transition_count,

        "successful_target_transitions": successful_target_transitions,

        "pending_targets_at_end": {

            tls: target

            for tls, target in pending_targets.items()

            if target is not None

        },

        "teleport_warning_count": teleport_count,

        "tripinfo_file": str(TRIPINFO.relative_to(ROOT)),

        "sumo_log_file": str(SUMO_LOG.relative_to(ROOT)),

    }



    SCORE_LOG = JSON_OUT.parent / "decision_score_log.csv"

    import csv



    if decision_score_records:

        with SCORE_LOG.open("w", newline="", encoding="utf-8") as handle:

            writer = csv.DictWriter(

                handle,

                fieldnames=list(decision_score_records[0].keys()),

            )

            writer.writeheader()

            writer.writerows(decision_score_records)



    JSON_OUT.write_text(

        json.dumps(metrics, indent=2),

        encoding="utf-8",

    )



    with CSV_OUT.open(

        "w", newline="", encoding="utf-8"

    ) as file:

        writer = csv.DictWriter(file, fieldnames=metrics.keys())

        writer.writeheader()

        writer.writerow(metrics)



    print(json.dumps(metrics, indent=2))

    print(f"\nSaved: {JSON_OUT}")

    print(f"Saved: {CSV_OUT}")





if __name__ == "__main__":

    main()
