# Intelligent Traffic Signal Coordination - Benchmark Results

## Experimental setup

- Simulator: SUMO, controlled through TraCI.
- Controllers: static signal timing, Max-Pressure V1, and tabular Q-learning.
- Evaluation seeds: 314, 2718, 2027, 8675309, 12345.
- Traffic demand: 500 vehicles per run; all 15 runs completed all 500 vehicles.
- Q-learning: one frozen learned policy, evaluated with epsilon = 0.0.
- Reported values are means and sample standard deviations across five seeds.

## Results

| Controller | Metric | Mean | Sample SD |
|---|---|---:|---:|
| Static | Mean trip duration (s) | 113.457 | 4.012 |
| Static | Mean waiting time (s) | 34.606 | 3.045 |
| Static | Mean time loss (s) | 56.952 | 3.934 |
| Static | Mean sampled queue length | 13.954 | 1.238 |
| Max-Pressure V1 | Mean trip duration (s) | 90.549 | 1.625 |
| Max-Pressure V1 | Mean waiting time (s) | 13.596 | 0.786 |
| Max-Pressure V1 | Mean time loss (s) | 34.048 | 1.476 |
| Max-Pressure V1 | Mean sampled queue length | 5.036 | 0.274 |
| Tabular Q-learning | Mean trip duration (s) | 93.495 | 2.607 |
| Tabular Q-learning | Mean waiting time (s) | 16.906 | 1.805 |
| Tabular Q-learning | Mean time loss (s) | 37.001 | 2.552 |
| Tabular Q-learning | Mean sampled queue length | 6.422 | 0.680 |

## Reduction relative to static timing

| Metric | Max-Pressure V1 | Q-learning |
|---|---:|---:|
| Mean trip duration | 20.19% | 17.59% |
| Mean waiting time | 60.71% | 51.15% |
| Mean time loss | 40.22% | 35.03% |
| Mean sampled queue length | 63.91% | 53.98% |

## Interpretation

Max-Pressure V1 achieved the lowest mean value on all four reported metrics in this experiment. Tabular Q-learning improved on static timing across all four metrics, but did not outperform Max-Pressure V1 on this benchmark.

The Q-learning results represent one frozen Q-table tested on five traffic seeds, not five independently trained policies. These findings apply only to the tested SUMO network, demand, controller implementations, and seeds. They do not establish a universal controller ranking or real-world deployment readiness.

## Reproducibility

- `benchmark_source_matched.csv` preserves the matched three-controller source rows.
- `benchmark_results.csv` contains the corresponding tracked results, including the 500-arrival count for each run.
- `benchmark_summary.csv` and `benchmark_summary.json` report the aggregate means and sample standard deviations.
- The source experiments and intermediate outputs are under `outputs/`, which is ignored by Git. The tracked source CSV preserves the matched benchmark data without requiring those intermediate output files.
- The report documents existing results; it does not rerun simulations.
