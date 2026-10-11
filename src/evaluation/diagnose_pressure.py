from pathlib import Path
from collections import defaultdict
import sumo
import traci

ROOT = Path(__file__).resolve().parents[2]
SUMO = Path(sumo.SUMO_HOME) / "bin" / "sumo.exe"
CONFIG = ROOT / "configs" / "simulation.sumocfg"


def get_logic(tls_id):
    active = traci.trafficlight.getProgram(tls_id)
    return next(
        p for p in traci.trafficlight.getAllProgramLogics(tls_id)
        if p.programID == active
    )


def movement_diagnostics(tls_id, phase_index):
    logic = get_logic(tls_id)
    state = logic.phases[phase_index].state
    links = traci.trafficlight.getControlledLinks(tls_id)

    movements = []
    for i, signal in enumerate(state):
        if signal not in ("G", "g") or i >= len(links):
            continue
        for connection in links[i]:
            if len(connection) < 2:
                continue
            incoming, outgoing = connection[0], connection[1]
            outgoing_edge = traci.lane.getEdgeID(outgoing)

            stopped_demand = 0
            all_vehicles = traci.lane.getLastStepVehicleIDs(incoming)
            for veh_id in all_vehicles:
                if traci.vehicle.getSpeed(veh_id) >= 0.1:
                    continue
                route = traci.vehicle.getRoute(veh_id)
                route_index = traci.vehicle.getRouteIndex(veh_id)
                if (
                    route_index + 1 < len(route)
                    and route[route_index + 1] == outgoing_edge
                ):
                    stopped_demand += 1

            outgoing_queue = traci.lane.getLastStepHaltingNumber(outgoing)
            movements.append({
                "signal": i,
                "incoming": incoming,
                "outgoing": outgoing,
                "demand": stopped_demand,
                "downstream_queue": outgoing_queue,
                "pressure": stopped_demand - outgoing_queue,
            })

    return movements


traci.start([
    str(SUMO), "-c", str(CONFIG),
    "--no-step-log", "true", "--seed", "42",
])

try:
    # Advance a short distance so the diagnostic samples real traffic.
    for _ in range(100):
        traci.simulationStep()

    for tls_id in sorted(traci.trafficlight.getIDList()):
        logic = get_logic(tls_id)
        print(f"\n{'=' * 76}\nTLS {tls_id}")

        for phase_index, phase in enumerate(logic.phases):
            if not any(c in ("G", "g") for c in phase.state):
                continue
            if any(c in ("y", "Y") for c in phase.state):
                continue

            rows = movement_diagnostics(tls_id, phase_index)
            print(f"\nPhase {phase_index}: {phase.state}")
            print(
                f"{'Signal':>6}  {'Incoming':<14} {'Outgoing':<14} "
                f"{'Demand':>7} {'DownQ':>7} {'Pressure':>9}"
            )
            for row in rows:
                print(
                    f"{row['signal']:>6}  {row['incoming']:<14} "
                    f"{row['outgoing']:<14} {row['demand']:>7} "
                    f"{row['downstream_queue']:>7} "
                    f"{row['pressure']:>9}"
                )

            total = sum(row["pressure"] for row in rows)
            print(f"Movement-summed phase score: {total}")
finally:
    if traci.isLoaded():
        traci.close()
