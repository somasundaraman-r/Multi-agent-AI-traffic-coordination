# Multi-Agent AI for Intelligent Traffic Coordination

## Evaluation results

SUMO evaluation across five matched random seeds (100 to 104), with 500 expected vehicles per run.

| Metric (lower is better) | Max-Pressure | Independent DQN |
|---|---:|---:|
| Mean trip duration (s) | 90.884 | 147.650 |
| Mean waiting time (s) | 13.702 | 59.292 |
| Mean time loss (s) | 34.388 | 91.162 |
| Mean sampled queue length | 5.243 | 21.504 |

### Completion

- Max-Pressure: 2500/2500 vehicles arrived across five runs.
- Independent DQN: 2500/2500 vehicles arrived across five runs.

### Interpretation

Max-Pressure achieved lower mean trip duration, waiting time, time loss, and sampled queue length than the current Independent DQN checkpoint on these five matched seeds. Both controllers completed all expected trips in the recorded evaluations.

The DQN result should be treated as an experimental baseline, not as an improvement over Max-Pressure. Further training or tuning would require new evaluations before claiming a performance gain.

### Reproducibility

- Scenario: project SUMO configuration.
- Controllers: Max-Pressure heuristic and trained Independent DQN checkpoint.
- Evaluation seeds: 100, 101, 102, 103, 104.
- Expected traffic demand: 500 vehicles per run.
- Source metrics remain in the respective `outputs` subdirectories.
