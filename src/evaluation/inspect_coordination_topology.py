from pathlib import Path
import sumo
import traci

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "configs" / "simulation.sumocfg"
SUMO = Path(sumo.SUMO_HOME) / "bin" / "sumo.exe"

command = [
    str(SUMO),
    "-c", str(CONFIG),
    "--no-step-log", "true",
    "--duration-log.disable", "true",
    "--seed", "42",
]

try:
    traci.start(command)

    tls_ids = sorted(traci.trafficlight.getIDList())
    controlled_lanes = {}

    for tls_id in tls_ids:
        controlled_lanes[tls_id] = set(
            traci.trafficlight.getControlledLanes(tls_id)
        )

    print("\n========== TRAFFIC LIGHTS ==========")
    print("Traffic-light IDs:", tls_ids)

    print("\n========== SIGNAL PHASES ==========")
    for tls_id in tls_ids:
        logic = next(
            p for p in traci.trafficlight.getAllProgramLogics(tls_id)
            if p.programID == traci.trafficlight.getProgram(tls_id)
        )

        print(f"\nTraffic light: {tls_id}")
        for index, phase in enumerate(logic.phases):
            print(
                f"  phase={index}, duration={phase.duration}, "
                f"state={phase.state}"
            )

    print("\n========== INTER-INTERSECTION MOVEMENTS ==========")
    found = 0

    for tls_id in tls_ids:
        links = traci.trafficlight.getControlledLinks(tls_id)

        for signal_index, signal_links in enumerate(links):
            for connection in signal_links:
                if len(connection) < 2:
                    continue

                incoming, outgoing = connection[0], connection[1]

                downstream_tls = [
                    other_tls
                    for other_tls in tls_ids
                    if other_tls != tls_id
                    and outgoing in controlled_lanes[other_tls]
                ]

                if downstream_tls:
                    found += 1
                    print(
                        f"{tls_id} -- signal {signal_index}: "
                        f"{incoming} -> {outgoing}; "
                        f"downstream agent(s)={downstream_tls}"
                    )

    if found == 0:
        print(
            "No direct lane matches found between controlled "
            "intersections. We will inspect edge connectivity next."
        )

    print("\n========== CONTROLLED LANES ==========")
    for tls_id in tls_ids:
        print(f"{tls_id}: {sorted(controlled_lanes[tls_id])}")

finally:
    if traci.isLoaded():
        traci.close()
