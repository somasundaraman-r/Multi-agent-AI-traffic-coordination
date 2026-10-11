import csv
import json
import os
import subprocess
import sys
from pathlib import Path
from statistics import mean, stdev

ROOT = Path(__file__).resolve().parents[2]
SEEDS = [13579, 24680, 4242, 31415, 20261011]

QL_SUMMARY = ROOT / "outputs/q_learning_v2/evaluate_multiseed_summary.csv"
OUT = ROOT / "outputs/q_learning_v2/matched_comparison"
OUT.mkdir(parents=True, exist_ok=True)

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

METRICS = [
    "mean_trip_duration_s",
    "mean_waiting_time_s",
    "mean_time_loss_s",
    "mean_sampled_queue_length",
]

if not QL_SUMMARY.exists():
    raise SystemExit(f"Missing Q-learning evaluation: {QL_SUMMARY}")

with QL_SUMMARY.open(newline="", encoding="utf-8-sig") as f:
    ql_rows = list(csv.DictReader(f))

ql_by_seed = {int(r["seed"]): r for r in ql_rows}
if set(ql_by_seed) != set(SEEDS):
    raise SystemExit(
        f"Q-learning seeds do not match expected seeds. "
        f"Expected {SEEDS}; found {sorted(ql_by_seed)}"
    )

all_rows = []

for seed in SEEDS:
    seed_dir = OUT / f"seed_{seed}"
    seed_dir.mkdir(parents=True, exist_ok=True)

    ql = ql_by_seed[seed]
    if int(float(ql["vehicles_arrived"])) != 500:
        raise SystemExit(f"Q-learning run incomplete for seed {seed}")

    ql_record = {
        "seed": seed,
        "controller": "q_learning_v2",
        **{m: float(ql[m]) for m in METRICS},
        "vehicles_arrived": int(float(ql["vehicles_arrived"])),
    }
    (seed_dir / "q_learning_v2.json").write_text(
        json.dumps(ql_record, indent=2), encoding="utf-8"
    )
    all_rows.append(ql_record)

    for name, config in CONTROLLERS.items():
        print(f"\n{'=' * 60}\nRunning {name} | seed={seed}\n{'=' * 60}")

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
            raise FileNotFoundError(f"Missing metrics: {metrics_path}")

        metrics = json.loads(metrics_path.read_text(encoding="utf-8"))
        actual_seed = int(metrics.get("seed", seed))
        if actual_seed != seed:
            raise RuntimeError(
                f"{name} seed mismatch: expected {seed}, got {actual_seed}"
            )

        arrived = int(metrics.get("vehicles_arrived", 0))
        if arrived != 500:
            raise RuntimeError(
                f"Incomplete run: {name}, seed={seed}, arrived={arrived}"
            )

        record = {
            "seed": seed,
            "controller": name,
            **{
                m: float(metrics[m])
                for m in METRICS
                if metrics.get(m) is not None
            },
            "vehicles_arrived": arrived,
        }

        (seed_dir / f"{name}.json").write_text(
            json.dumps(metrics, indent=2), encoding="utf-8"
        )
        all_rows.append(record)

fields = ["seed", "controller", *METRICS, "vehicles_arrived"]
csv_path = OUT / "matched_results.csv"
with csv_path.open("w", newline="", encoding="utf-8") as f:
    writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
    writer.writeheader()
    writer.writerows(sorted(all_rows, key=lambda r: (r["seed"], r["controller"])))

print("\n========== MATCHED-SEED SUMMARY ==========")
controllers = ["static", "max_pressure", "q_learning_v2"]
by_controller = {
    name: [r for r in all_rows if r["controller"] == name]
    for name in controllers
}

for name in controllers:
    rows = by_controller[name]
    print(f"\n{name.upper()} | runs={len(rows)}")
    for metric in METRICS:
        values = [r[metric] for r in rows]
        print(f"  {metric}: mean={mean(values):.3f}, SD={stdev(values):.3f}")

print("\n========== PAIRED PERCENT CHANGE ==========")
print("Negative values mean Q-learning v2 is lower (better) for these metrics.")
for baseline in ["static", "max_pressure"]:
    print(f"\nQ-learning v2 vs {baseline}:")
    base_by_seed = {r["seed"]: r for r in by_controller[baseline]}
    for metric in METRICS:
        changes = []
        for qrow in by_controller["q_learning_v2"]:
            base_value = base_by_seed[qrow["seed"]][metric]
            if base_value:
                changes.append(
                    100 * (qrow[metric] - base_value) / base_value
                )
        print(f"  {metric}: mean paired change={mean(changes):+.2f}%")

print("\nCompleted runs:", len(all_rows))
print("Saved matched results:", csv_path)
print("Saved per-seed JSON files:", OUT)
