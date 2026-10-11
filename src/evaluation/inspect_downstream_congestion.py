import json
from pathlib import Path
import statistics

import sumo
import traci

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "configs" / "simulation.sumocfg"
SUMO = Path(sumo.SUMO_HOME) / "bin" / "sumo.exe"
SEED = 42
SPACING = 7.5

command = [
    str(SUMO),
    "-c", str(CONFIG),
    "--no-step-log", "true",
    "--duration-log.disable", "true",
    "--seed", str(SEED),
]

try:
    traci.start(command)

    tls_ids = sorted(traci.trafficlight.getIDList())
    controlled_lanes = {
        tls: set(traci.trafficlight.getControlledLanes(tls))
        for tls in tls_ids
    }

    lane_owner = {}
    for tls, lanes in controlled_lanes.items():
        for lane in lanes:
            lane_owner[lane] = tls

    # Identify outgoing lanes that belong to another agent.
    shared_lanes = {}

    for tls in tls_ids:
        links = traci.trafficlight.getControlledLinks(tls)

        for signal_links in links:
            for connection in signal_links:
                if len(connection) < 2:
                    continue

                incoming, outgoing = connection[0], connection[1]
                downstream = lane_owner.get(outgoing)

                if downstream is not None and downstream != tls:
                    key = (tls, downstream, outgoing)
                    shared_lanes.setdefault(key, set()).add(incoming)

    samples = {key: [] for key in shared_lanes}
    steps = 0

    print("Traffic lights:", tls_ids)
    print("Cross-agent lane connections:", len(shared_lanes))

    for key, incoming_lanes in sorted(shared_lanes.items()):
        source, destination, outgoing = key
        print(
            f"  {source} -> {destination}: "
            f"{', '.join(sorted(incoming_lanes))} -> {outgoing}"
        )

    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        steps += 1

        for key in shared_lanes:
            outgoing = key[2]
            queue = traci.lane.getLastStepHaltingNumber(outgoing)
            length = traci.lane.getLength(outgoing)
            capacity = max(length / SPACING, 1.0)
            ratio = queue / capacity

            samples[key].append({
                "queue": queue,
                "ratio": ratio,
            })

    print("\n========== DOWNSTREAM CONGESTION RESULTS ==========")
    print("Simulation steps:", steps)

    for key, observations in sorted(samples.items()):
        source, destination, lane = key

        if not observations:
            continue

        queues = [item["queue"] for item in observations]
        ratios = sorted(item["ratio"] for item in observations)
        n = len(ratios)

        def percentile(p):
            return ratios[min(int((n - 1) * p), n - 1)]

        result = {
            "source_agent": source,
            "downstream_agent": destination,
            "lane": lane,
            "max_queue": max(queues),
            "mean_queue": round(statistics.mean(queues), 3),
            "max_occupancy_proxy": round(max(ratios), 4),
            "p95_occupancy_proxy": round(percentile(0.95), 4),
            "fraction_above_0.25": round(
                sum(value > 0.25 for value in ratios) / n, 4
            ),
            "fraction_above_0.50": round(
                sum(value > 0.50 for value in ratios) / n, 4
            ),
            "fraction_above_0.75": round(
                sum(value > 0.75 for value in ratios) / n, 4
            ),
        }

        print(json.dumps(result))

finally:
    if traci.isLoaded():
        traci.close()
