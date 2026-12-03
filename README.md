# Multi-Agent AI for Intelligent Traffic Coordination

A SUMO-based project for implementing and comparing adaptive traffic-signal controllers using Python and TraCI. It includes fixed-time control, Max-Pressure control, and reinforcement-learning experiments.

The project is an experimental simulation study. It does not demonstrate a controller deployed on physical roads.

## Controllers and evaluation

- **Fixed-time baseline:** predefined signal phases.
- **Max-Pressure:** adaptive signal selection based on upstream and downstream queue pressure.
- **Independent DQN:** separate learning agents controlling intersections.

The current final comparison evaluates Max-Pressure and a saved Independent DQN checkpoint on five matched random seeds (100–104), with 500 expected vehicles per run.

| Metric (lower is better) | Max-Pressure | Independent DQN |
|---|---:|---:|
| Mean trip duration (s) | 90.884 | 147.650 |
| Mean waiting time (s) | 13.702 | 59.292 |
| Mean time loss (s) | 34.388 | 91.162 |
| Mean sampled queue length | 5.243 | 21.504 |
| Vehicles arrived | 2500/2500 | 2500/2500 |

**Result:** Max-Pressure outperformed the current DQN checkpoint on all four reported average traffic-efficiency metrics in this five-seed evaluation. Both controllers completed all expected trips. The DQN result is an experimental baseline, not an improvement over Max-Pressure.

These figures apply only to the included SUMO scenario, demand, controller settings and evaluation seeds. They should not be generalized to other networks or real-world traffic.

## Other benchmark results

The repository also contains `results/benchmark_report.md`, which reports a separate experiment comparing static timing, Max-Pressure V1 and tabular Q-learning on five different seeds (314, 2718, 2027, 8675309 and 12345).

That benchmark is a distinct experiment. Its values must not be combined with the five-seed Max-Pressure versus Independent DQN comparison above. In the separate benchmark, tabular Q-learning improved on static timing but did not outperform Max-Pressure V1 on the four reported metrics.

## Repository layout

- `configs/` - SUMO simulation configuration.
- `data/network/` - road network definition.
- `data/traffic/` - traffic demand definition.
- `src/evaluation/` - baseline, Max-Pressure, DQN and benchmark evaluation scripts.
- `src/learning/` - DQN training implementation.
- `scripts/` - experiment analysis utilities.
- `results/` - tracked benchmark tables, summaries, plot and Q-table artifact.
- `reports/` - final comparison report.
- `outputs/` - local experiment outputs and checkpoints; not tracked in this repository.

## Requirements

- Python
- SUMO
- SUMO's TraCI and sumolib Python packages
- NumPy
- PyTorch

Install the Python dependencies:

```powershell
python -m venv .venv
.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install -r requirements.txt
```

Install SUMO separately and ensure its binaries and tools are available to the environment. The Python packages alone do not install the SUMO simulator.

## Run evaluations

From the repository root:

```powershell
python src/evaluation/run_baseline.py
python src/evaluation/run_max_pressure.py
```

Review the output paths in each script before rerunning experiments so existing local results are not unintentionally overwritten.

The DQN implementation is in `src/learning/train_dqn.py`. Training and evaluation require the SUMO scenario files and can take substantially longer than unit-level checks.

## Reproducibility and interpretation

The final comparison report records the scenario, controllers, seeds and expected demand. The separate tracked benchmark report records its own seeds and results. Re-running an experiment may produce different results depending on software versions, configuration and training randomness.

Trip duration, waiting time, time loss and sampled queue length are simulation metrics. They are not evidence of real-world safety, emissions reduction or deployment readiness.

## Limitations

- Experiments cover a small set of simulated scenarios and seeds.
- The current Independent DQN checkpoint underperforms Max-Pressure in the reported final comparison.
- Reward design, training stability and generalization require further work.
- Results from SUMO do not establish performance on physical roads.

## License

No open-source license has been selected. Until a license is added, do not assume the repository grants permission to reuse or redistribute its code.
