# Multi-Agent AI for Intelligent Traffic Coordination

A SUMO-based research and engineering project for evaluating adaptive traffic-signal control using Python, TraCI, and reinforcement learning.

The current project focuses on two controller families:
- **V1:** fixed-time baseline and adaptive Max-Pressure control.
- **V2:** Independent Deep Q-Network (DQN) agents controlling four traffic lights.

The objective is to measure controller behaviour with repeatable simulation experiments, not to assume that a learned controller is automatically better than a heuristic.

## Architecture

- **Simulation:** SUMO and TraCI.
- **Network:** the included SUMO configuration and traffic-demand scenario.
- **V1 baselines:** fixed-time control and Max-Pressure.
- **V2 learning:** four independent DQN agents, with saved training history and checkpoint.
- **Evaluation:** trip duration, waiting time, time loss, sampled queue length, and vehicle completion.

## Evaluation results

The current comparison evaluates the Max-Pressure controller and the saved Independent DQN checkpoint on the same five random seeds (100-104), with 500 expected vehicles per run.

| Metric (lower is better) | V1 Max-Pressure | V2 Independent DQN |
|---|---:|---:|
| Mean trip duration (s) | 90.884 | 147.650 |
| Mean waiting time (s) | 13.702 | 59.292 |
| Mean time loss (s) | 34.388 | 91.162 |
| Mean sampled queue length | 5.243 | 21.504 |
| Vehicles arrived | 2500/2500 | 2500/2500 |

**Interpretation:** Max-Pressure outperformed the current DQN checkpoint on all four reported average traffic-efficiency metrics in this five-seed evaluation. Both controllers completed all expected trips. The current DQN result is an experimental baseline, not a demonstrated improvement over Max-Pressure.

These results apply to this simulated network, demand, controller configuration, and set of seeds. They do not establish real-world deployment readiness or guarantee the same ranking on other traffic scenarios.

The final comparison report is versioned at `reports/FINAL_RESULTS_REPORT.md`. Detailed per-seed metrics and the trained checkpoint remain in the local `outputs/` directory, which is excluded from Git.

## Repository layout

- `configs/` - SUMO configuration.
- `src/evaluation/run_baseline.py` - static baseline evaluation.
- `src/evaluation/run_max_pressure.py` - Max-Pressure evaluation.
- `src/learning/train_dqn.py` - DQN training implementation.
- `outputs/dqn_max_green_train/` - local checkpoint and training history.
- `outputs/max_pressure_seed100_104/` - five-seed Max-Pressure metrics.
- `outputs/max_pressure_seed100_matched/` - Max-Pressure seed-100 metrics.
- `outputs/dqn_max_green_eval_seeds100_104/` - DQN evaluation metrics.
- `reports/FINAL_RESULTS_REPORT.md` - generated comparison report.
- `requirements.txt` - Python dependencies.

## Setup

1. Install SUMO and ensure its installation is accessible to TraCI and the Python environment.
2. Create and activate a Python virtual environment.
3. Install dependencies:

   ```powershell
   python -m pip install -r requirements.txt
   ```

4. Confirm that the SUMO configuration, network, and demand files are present before running experiments.

## Running the baselines

From the repository root, with the virtual environment active:

```powershell
python src/evaluation/run_baseline.py
python src/evaluation/run_max_pressure.py
```

These scripts write metrics to the configured output directory. Check the output paths in the scripts before rerunning if you want to preserve existing results.

## DQN experiment

The DQN implementation is in `src/learning/train_dqn.py`. The current trained checkpoint was produced with 30 training episodes and is saved locally at `outputs/dqn_max_green_train/checkpoint.pt`.

The saved checkpoint and evaluation metrics are experimental artifacts; retraining can produce different results. Inspect the training script's configuration and entry point before starting another run. Do not interpret training completion alone as evidence of improved traffic performance.

## Limitations

- Evaluation covers one simulated traffic scenario and five evaluation seeds.
- The current DQN checkpoint underperforms Max-Pressure on the reported metrics.
- Training instability and reward design require further investigation before claiming a learned-policy improvement.
- Results from SUMO do not by themselves demonstrate performance on physical roads.

## License

No open-source license has been selected. Until one is added, the repository should not be assumed to grant permission to reuse or redistribute its code.
