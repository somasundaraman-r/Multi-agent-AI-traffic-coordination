import csv
import json
import math
from collections import Counter
from pathlib import Path

ROOT = Path.cwd()
LOG_ROOT = ROOT / "outputs/multi_agent_v3_comparison/patched"
OUTPUT = ROOT / "outputs/multi_agent_v3_comparison/weight_sensitivity_recomputed.csv"
WEIGHTS = [0, 4, 8, 16, 24, 32, 48, 64]
TOL = 1e-8


def phase_id(value):
    return str(int(float(value)))


def choose_first_max(scores, phases):
    # Match Python max(dict, key=dict.get): first phase wins exact ties.
    return max(phases, key=scores.__getitem__)


def load_records():
    records = []

    for seed_dir in sorted(
        LOG_ROOT.glob("seed_*"),
        key=lambda p: int(p.name.split("_")[1]),
    ):
        path = seed_dir / "decision_score_log.csv"
        if not path.exists():
            raise FileNotFoundError(path)

        with path.open("r", newline="", encoding="utf-8-sig") as handle:
            rows = list(csv.DictReader(handle))

        for row in rows:
            base = json.loads(row["all_base_phase_scores"])
            coordinated = json.loads(row["all_coordinated_phase_scores"])
            penalties = json.loads(row["all_phase_penalties"])

            if not isinstance(base, dict) or not isinstance(coordinated, dict) or not isinstance(penalties, dict):
                raise ValueError(f"Expected phase dictionaries in {path}")

            phases = list(base)
            if not phases or set(phases) != set(coordinated) or set(phases) != set(penalties):
                raise ValueError(f"Empty or inconsistent phase keys: {path}, step={row['step']}")

            base_scores = {p: float(base[p]) for p in phases}
            logged_scores = {p: float(coordinated[p]) for p in phases}
            penalties8 = {p: float(penalties[p]) for p in phases}

            if not all(
                math.isclose(
                    base_scores[p] - penalties8[p],
                    logged_scores[p],
                    rel_tol=TOL,
                    abs_tol=TOL,
                )
                for p in phases
            ):
                raise ValueError(
                    f"Weight-8 scores do not reconstruct: {path}, "
                    f"step={row['step']}, light={row['traffic_light']}"
                )

            current = phase_id(row["current_phase"])
            base_best_logged = phase_id(row["base_best_phase"])
            weight8_best_logged = phase_id(row["coordinated_best_phase"])

            if current not in base_scores:
                raise ValueError(f"Current phase is not scored: {path}, step={row['step']}")
            if choose_first_max(base_scores, phases) != base_best_logged:
                raise ValueError(f"Baseline tie-breaking mismatch: {path}, step={row['step']}")
            if choose_first_max(logged_scores, phases) != weight8_best_logged:
                raise ValueError(f"Logged coordinated selection inconsistent with scores: {path}, step={row['step']}")

            records.append({
                "seed": int(seed_dir.name.split("_")[1]),
                "step": row["step"],
                "traffic_light": row["traffic_light"],
                "current_phase": current,
                "base_best_phase": base_best_logged,
                "logged_weight8_phase": weight8_best_logged,
                "phases": phases,
                "base_scores": base_scores,
                "penalties8": penalties8,
            })

    if not records:
        raise RuntimeError(f"No decision records found under {LOG_ROOT}")

    return records


def analyze(records):
    overall = []
    per_seed = []
    weight8_mismatches = []

    for weight in WEIGHTS:
        stats = Counter()
        seed_stats = {}

        for record in records:
            seed = record["seed"]
            ss = seed_stats.setdefault(seed, Counter())
            phases = record["phases"]

            scores = {
                p: record["base_scores"][p]
                   - record["penalties8"][p] * weight / 8.0
                for p in phases
            }
            best = choose_first_max(scores, phases)

            top = max(scores.values())
            tied_top = sum(
                math.isclose(value, top, rel_tol=1e-10, abs_tol=1e-10)
                for value in scores.values()
            ) > 1

            changed = best != record["base_best_phase"]
            matches8 = best == record["logged_weight8_phase"]
            current = record["current_phase"]

            # The current phase is validated to exist in the score dictionary.
            switch_eligible = best != current and scores[best] > scores[current]

            for counter in (stats, ss):
                counter["decisions"] += 1
                counter["changed_vs_base"] += int(changed)
                counter["matches_logged_weight8"] += int(matches8)
                counter["selection_ties"] += int(tied_top)
                counter["switch_eligible_decisions"] += int(switch_eligible)

            if weight == 8 and not matches8:
                weight8_mismatches.append({
                    "seed": seed,
                    "step": record["step"],
                    "traffic_light": record["traffic_light"],
                    "calculated_phase": best,
                    "logged_phase": record["logged_weight8_phase"],
                })

        if weight == 8 and weight8_mismatches:
            raise RuntimeError(
                f"Weight-8 validation failed: {len(weight8_mismatches)} mismatches"
            )

        n = stats["decisions"]
        overall.append({
            "weight": weight,
            "decisions": n,
            "changed_vs_base": stats["changed_vs_base"],
            "changed_percent": round(100 * stats["changed_vs_base"] / n, 4),
            "matches_logged_weight8": stats["matches_logged_weight8"],
            "matches_logged_weight8_percent": round(100 * stats["matches_logged_weight8"] / n, 4),
            "selection_ties": stats["selection_ties"],
            "switch_eligible_decisions": stats["switch_eligible_decisions"],
        })

        for seed in sorted(seed_stats):
            ss = seed_stats[seed]
            sn = ss["decisions"]
            per_seed.append({
                "weight": weight,
                "seed": seed,
                "decisions": sn,
                "changed_vs_base": ss["changed_vs_base"],
                "changed_percent": round(100 * ss["changed_vs_base"] / sn, 4),
                "matches_logged_weight8": ss["matches_logged_weight8"],
                "matches_logged_weight8_percent": round(100 * ss["matches_logged_weight8"] / sn, 4),
                "selection_ties": ss["selection_ties"],
                "switch_eligible_decisions": ss["switch_eligible_decisions"],
            })

    return overall, per_seed


def main():
    records = load_records()
    overall, per_seed = analyze(records)

    fields = [
        "weight", "decisions", "changed_vs_base", "changed_percent",
        "matches_logged_weight8", "matches_logged_weight8_percent",
        "selection_ties", "switch_eligible_decisions",
    ]

    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    with OUTPUT.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(overall)

    seed_output = OUTPUT.with_name("weight_sensitivity_by_seed.csv")
    with seed_output.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=["weight", "seed"] + fields[1:])
        writer.writeheader()
        writer.writerows(per_seed)

    weight8 = next(row for row in overall if row["weight"] == 8)
    print("FIXED-DECISION SENSITIVITY ANALYSIS")
    print("Decisions:", len(records))
    print("Seeds:", sorted({r["seed"] for r in records}))
    print("Weight-8 validation:", weight8["matches_logged_weight8"], "/", len(records))
    print("\nOverall results:")
    for row in overall:
        print(row)

    print("\nPer-seed results saved:", seed_output)
    print("Overall results saved:", OUTPUT)
    print("Interpretation: counterfactual rankings on recorded decision states;")
    print("not full simulations or traffic-performance measurements at each weight.")


if __name__ == "__main__":
    main()
