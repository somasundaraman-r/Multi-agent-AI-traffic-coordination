# AI-Based Intelligent Traffic Signal Coordination

A simulation-based study of adaptive traffic signal control using SUMO
(Simulation of Urban MObility), TraCI, and tabular Q-learning.

The project compares a static signal controller, a Max-Pressure baseline,
and a Q-learning controller using traffic simulations and multiple random
seeds.

## Objectives

- Model traffic flow through a multi-intersection SUMO network.
- Implement reinforcement learning for adaptive traffic signal decisions.
- Compare learned control against static and pressure-based baselines.
- Measure travel duration, waiting time, time loss, and queue length.
- Evaluate experimental changes using reproducible simulation runs.

## Technology

- Python
- SUMO, TraCI, and SUMO network utilities
- Tabular Q-learning
- CSV and JSON experiment outputs
- SVG benchmark visualization

## Controllers

### Static signal timing
A reference controller with fixed signal timing.

### Max-Pressure
An adaptive baseline that uses traffic pressure to select signal phases.

### Tabular Q-learning
A reinforcement-learning controller that learns action values from
traffic states and rewards. Evaluation uses a frozen learned policy
with exploration disabled.

### Multi-agent coordination experiments
Additional experimental controllers investigate coordination between
intersections. Their results should be interpreted separately from the
three-controller benchmark below.

## Benchmark results

The matched benchmark uses five held-out traffic seeds (314, 2718, 2027, 8675309, 12345),
500 vehicles per run, and 15 completed controller runs in total.
Q-learning uses one frozen policy with exploration disabled during evaluation.

| Controller | Mean trip duration (s) | Mean waiting time (s) | Mean time loss (s) | Mean sampled queue |
|---|---:|---:|---:|---:|
| Static | 113.457 | 34.606 | 56.952 | 13.954 |
| Max-Pressure V1 | 90.549 | 13.596 | 34.048 | 5.036 |
| Tabular Q-learning | 93.495 | 16.906 | 37.001 | 6.422 |

Lower values are better for all four metrics. Relative to static timing,
Max-Pressure V1 reduced mean waiting time by 60.71%,
while Q-learning reduced it by 51.15%.
Max-Pressure V1 achieved the lowest mean value for all four metrics in this experiment.
Q-learning improved on static timing but did not outperform Max-Pressure V1.

This is a result for the tested network, traffic demand, controller implementations,
and five seeds - not a universal ranking or evidence of real-road deployment readiness.
The five Q-learning runs evaluate one frozen Q-table; they are not five independent training runs.

See `results/benchmark_report.md` for sample standard deviations and the detailed interpretation.

## Repository layout

- `src/evaluation/` — controller and evaluation scripts
- `configs/` — SUMO simulation configuration
- `data/` — traffic network and demand files
- `results/benchmark_summary.csv` — benchmark means and standard deviations
- `results/benchmark_summary.json` — machine-readable benchmark summary
- `results/benchmark_report.md` — experimental results and interpretation
- `results/benchmark_comparison.svg` — controller comparison chart
- `requirements.txt` — Python package requirements

## Setup

1. Install a compatible SUMO release and make sure SUMO is available
   on your system PATH.
2. Create and activate a Python virtual environment.
3. Install the Python dependencies:

   ```powershell
   python -m pip install -r requirements.txt
   ```

4. Check that SUMO, TraCI, and the network/configuration files are
   accessible before launching an experiment.

## Reproducibility

The `results/` files summarize an existing five-seed benchmark; they
do not rerun the experiments. Use the corresponding scripts in
`src/evaluation/` to inspect the implementation and reproduce runs.
Check each script's entry point and options before running it, because
training and evaluation modes differ.

### Multi-agent coordination weight sensitivity

The patched multi-agent controller records per-phase base scores and
coordination penalties in its decision logs. The sensitivity-analysis
script reconstructs phase rankings at coordination weights 0, 4, 8, 16,
24, 32, 48, and 64 from the five recorded patched-controller runs.

Run from the repository root with the project Python environment active:

```powershell
python scripts/analyze_weight_sensitivity.py
```

The script validates the recorded weight-8 scores against the logged
base scores and penalties, checks phase-selection consistency, and verifies
that reconstructed weight-8 selections match the recorded selections.
It writes these outputs under `outputs/multi_agent_v3_comparison/`:

- `weight_sensitivity_recomputed.csv`: aggregate results across seeds.
- `weight_sensitivity_by_seed.csv`: results for each seed and weight.

This is a fixed-decision counterfactual analysis. It rescales the recorded
weight-8 penalties and recalculates phase rankings on the same recorded
decision states, using the controller's first-maximum tie-breaking rule.
It does not rerun SUMO for each weight, and therefore does not measure
the effect of changing the weight on traffic queues, waiting times, trip
durations, or other simulation outcomes. Those claims require separate
full simulations at each weight.

The current patched logs contain 2,307 decisions across seeds 7, 42, 99,
123, and 2026. The weight-8 reconstruction matches all 2,307 logged
selections. In this fixed-state analysis, 8 decisions (0.3468%) select a
different phase from the uncoordinated base-score ranking at weight 8;
at weight 64, 13 decisions (0.5635%) do so. These are ranking-change
counts, not evidence that a higher weight improves traffic performance.

The pre-existing `weight_sensitivity.csv` is a legacy artifact: it contains
2,323 decisions and does not reproduce the current patched-log results.
Do not treat it as the output of the current analysis script. The
`outputs/` directory is Git-ignored, so regenerate the CSV files using the
command above when needed.

## Limitations

- Results depend on the selected SUMO network, traffic demand, seeds,
  and controller configuration.
- Tabular Q-learning performance depends on state representation,
  reward design, training, and exploration settings.
- A small simulation benchmark does not demonstrate readiness for
  deployment on real roads.
- The multi-agent coordination experiments are experimental and should
  not be described as outperforming a baseline without supporting
  comparative results.

## License

No license has been selected yet. All rights are reserved unless a
license is added to this repository.
