# Analysis (member_4)

- `stats.py`: paired bootstrap intervals, Wilcoxon signed-rank, Holm correction, passing-side and Wasserstein distances (docs/evaluation_protocol.md).
- `tests/`: run with `python3 -m pytest analysis/tests`.
- `run_metrics.py`: per-run metrics.json (called by tools/run_one.sh).
- `report.py` (T3.6): `python3 analysis/report.py` reads every final-seed run under `runs/` and writes `analysis/out/`: runs_table.csv, encounters.csv, summary.csv, comparisons.csv (each condition vs B1 and holo vs diff, paired by seed, bootstrap 95% interval, Wilcoxon, Holm) and black-and-white figures. Not yet included: the ETH/UCY human reference (T2.5) and the H1 robot-vs-human distances.

Numbers in the report come only from this folder's output.
