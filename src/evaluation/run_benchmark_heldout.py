import csv
import json
import os
import subprocess
import sys
from pathlib import Path
from statistics import mean

ROOT = Path.cwd()
SEEDS = [314, 2718, 2027, 8675309, 12345]
CONTROLLERS = {
    "static": {
        "script": ROOT / "src/evaluation/run_baseline.py",
        "metrics": ROOT / "outputs/baseline/metrics_static.json",
    },
    "max_pressure": {
        "script": ROOT / "src/evaluation/run_max_pressure.py",
        "metrics": ROOT / "outputs/baseline/metrics_max_pressure.json",
    },
}

RESULTS = ROOT / "outputs" / "heldout_comparison_verified"
RESULTS.mkdir(parents=True, exist_ok=True)

summary = []

for seed in SEEDS:
    for name, config in CONTROLLERS.items():
        print(f"\n{'=' * 65}")
        print(f"Running {name} | seed={seed}")
        print(f"{'=' * 65}")

        env = os.environ.copy()
        env["SUMO_SEED"] = str(seed)

        subprocess.run(
            [sys.executable, str(config["script"])],
            cwd=ROOT,
            env=env,
            check=True,
        )

        metrics_path = config["metrics"]
        if not metrics_path.exists():
            raise FileNotFoundError(
                f"Expected metrics file not created: {metrics_path}"
            )

        metrics = json.loads(
            metrics_path.read_text(encoding="utf-8")
        )

        if metrics.get("seed") != seed:
            raise RuntimeError(
                f"Seed mismatch for {name}: expected {seed}, "
                f"got {metrics.get('seed')}"
            )

        if metrics.get("vehicles_arrived", 0) != 500:
            raise RuntimeError(
                f"Incomplete run: {name}, seed={seed}, "
                f"arrived={metrics.get('vehicles_arrived')}"
            )

        destination = (
            RESULTS / f"seed_{seed}" / name / "metrics.json"
        )
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(metrics, indent=2),
            encoding="utf-8",
        )

        row = {
            "seed": seed,
            "controller": name,
            "mean_trip_duration_s": metrics.get(
                "mean_trip_duration_s"
            ),
            "mean_waiting_time_s": metrics.get(
                "mean_waiting_time_s"
            ),
            "mean_time_loss_s": metrics.get("mean_time_loss_s"),
            "mean_sampled_queue_length": metrics.get(
                "mean_sampled_queue_length"
            ),
            "vehicles_arrived": metrics.get("vehicles_arrived"),
        }
        summary.append(row)
        print("Saved:", destination.relative_to(ROOT))

csv_path = RESULTS / "benchmark_results.csv"
fields = [
    "seed",
    "controller",
    "mean_trip_duration_s",
    "mean_waiting_time_s",
    "mean_time_loss_s",
    "mean_sampled_queue_length",
    "vehicles_arrived",
]

with csv_path.open("w", newline="", encoding="utf-8") as f:
    writer = csv.DictWriter(f, fieldnames=fields)
    writer.writeheader()
    writer.writerows(summary)

print("\n========== FIVE-SEED AVERAGES ==========")

for controller in CONTROLLERS:
    rows = [r for r in summary if r["controller"] == controller]
    print(f"\n{controller.upper()}")

    for metric in fields[2:6]:
        values = [r[metric] for r in rows if r[metric] is not None]
        print(f"  {metric}: {mean(values):.3f}")

print("\nDetailed results:", csv_path)
print("Completed runs:", len(summary))
