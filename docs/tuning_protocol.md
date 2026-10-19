# Tuning protocol (T3.7, commit by Nov 7, before any tuning run)

Rules:

- Tuning uses **tuning seeds only** (1 to 10). Final seeds (101 to 120) are never used here.
- Change one variable at a time; keep the others at their current best.
- The score below picks every value. Write it before running anything.

## Score

`TODO`: one formula, for example a ranked rule such as "fewer personal-space intrusions first, then closeness to ETH/UCY, then time to goal".

## Latency budget

From the T1.8 table: the chosen model's 90th-percentile latency must be below `TODO` s.

## Variables

| Variable | Values to try | Stage | Phase | Owner |
| --- | --- | --- | --- | --- |
| Model | qwen2.5:0.5b, llama3.2:1b, llama3.2:3b | A3 | 1 | member_2 |
| Perception radius | TODO | A3 | 1 and 2 | member_2 |
| Planning horizon (`hold_s` range) | TODO | A3 | 1 and 2 | member_2 |
| History length and features | TODO | A2, A3 | 1 and 2 | member_3 |
| Prompt size | TODO | A3 | 1 and 2 | member_3 |
| B1 social costmap strength and spread | TODO | B1 | n/a | member_3 |
| B2 main weights | TODO | B2 | n/a | member_3 |

## Results

One table per variable: value, score with 95% interval, median and p90 latency, prompt tokens. The chosen value and reason go in `DECISIONS.md`.
