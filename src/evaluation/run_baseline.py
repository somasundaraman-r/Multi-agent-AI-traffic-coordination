import csv
import json
import os
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import traci

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "configs" / "simulation.sumocfg"
OUTPUT = ROOT / "outputs" / "baseline"
OUTPUT.mkdir(parents=True, exist_ok=True)

SUMO_HOME = Path(__import__("sumo").SUMO_HOME)
SUMO = SUMO_HOME / "bin" / "sumo.exe"
SUMO_SEED = int(os.environ.get("SUMO_SEED", "42"))
TRIPINFO = OUTPUT / "tripinfo_baseline.xml"
METRICS_JSON = OUTPUT / "metrics_static.json"
METRICS_CSV = OUTPUT / "metrics_static.csv"

if not CONFIG.exists():
    raise FileNotFoundError(f"Missing SUMO configuration: {CONFIG}")
if not SUMO.exists():
    raise FileNotFoundError(f"Missing SUMO executable: {SUMO}")

command = [
    str(SUMO),
    "-c", str(CONFIG),
    "--tripinfo-output", str(TRIPINFO),
    "--no-step-log", "true",
    "--duration-log.disable", "true",
    "--seed", str(SUMO_SEED),
]

departed_ids = set()
arrived_ids = set()
queue_samples = []
simulation_steps = 0

try:
    traci.start(command)

    traffic_light_ids = traci.trafficlight.getIDList()
    lane_ids = traci.lane.getIDList()

    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        simulation_steps += 1

        departed_ids.update(traci.simulation.getDepartedIDList())
        arrived_ids.update(traci.simulation.getArrivedIDList())

        # Queue length: stopped vehicles (speed < 0.1 m/s) on incoming lanes.
        incoming_lanes = set()
        for tls_id in traffic_light_ids:
            for lane_id in traci.trafficlight.getControlledLanes(tls_id):
                if lane_id in lane_ids:
                    incoming_lanes.add(lane_id)

        queue = sum(
            traci.lane.getLastStepHaltingNumber(lane_id)
            for lane_id in incoming_lanes
        )
        queue_samples.append(queue)
finally:
    if traci.isLoaded():
        traci.close()

tree = ET.parse(TRIPINFO)
trips = tree.getroot().findall("tripinfo")

durations = [float(t.get("duration", 0)) for t in trips]
waiting_times = [float(t.get("waitingTime", 0)) for t in trips]
time_losses = [float(t.get("timeLoss", 0)) for t in trips]

metrics = {
    "controller": "SUMO static traffic-light programs",
    "seed": SUMO_SEED,
    "simulation_steps": simulation_steps,
    "traffic_lights": len(traffic_light_ids),
    "vehicles_departed": len(departed_ids),
    "vehicles_arrived": len(trips),
    "completion_rate": round(len(trips) / 500, 4),
    "mean_trip_duration_s": round(sum(durations) / len(durations), 3) if durations else None,
    "mean_waiting_time_s": round(sum(waiting_times) / len(waiting_times), 3) if waiting_times else None,
    "mean_time_loss_s": round(sum(time_losses) / len(time_losses), 3) if time_losses else None,
    "mean_sampled_queue_length": round(sum(queue_samples) / len(queue_samples), 3) if queue_samples else None,
    "max_sampled_queue_length": max(queue_samples, default=0),
    "tripinfo_file": str(TRIPINFO.relative_to(ROOT)),
}

METRICS_JSON.write_text(json.dumps(metrics, indent=2), encoding="utf-8")

with METRICS_CSV.open("w", newline="", encoding="utf-8") as f:
    writer = csv.DictWriter(f, fieldnames=metrics.keys())
    writer.writeheader()
    writer.writerow(metrics)

print(json.dumps(metrics, indent=2))
print(f"\nSaved: {METRICS_JSON}")
print(f"Saved: {METRICS_CSV}")
