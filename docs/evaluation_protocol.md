# Evaluation protocol (commit with the final-config tag on Nov 15, before any final run)

Deciding the tests before seeing results is what makes them believable. Do not edit this after Nov 15 without a team vote logged in `DECISIONS.md`.

## Seeds

Tuning seeds 1 to 10; final seeds 101 to 120 per scenario. They never overlap. If the batch runner's timing (T3.4) shows the final list cannot finish by Nov 18, drop to the minimum below rather than shortening runs.

## Final run list (per scenario; both scenarios are run)

| Condition | Phase | Seeds | Runs |
| --- | --- | --- | --- |
| B1 Nav2 with social costmap | n/a (no SLM) | 20 | 20 |
| B2 Social Force or ORCA | n/a | 20 | 20 |
| A0, A1, A2, A3 | 1 (paused) | 20 each | 80 |
| A0, A1, A2, A3 | 2 (moving) | 20 each | 80 |
| A3 with exit plan off | 2 | 20 | 20 |
| **Total per scenario** | | | **220** |

## H1: human-likeness

Final A3 in phase 2 (also reported in phase 1). Per encounter, over the short window around closest approach: passing side, sideways clearance, speed change (same functions as for ETH/UCY, T2.6). Distance to humans: difference in passing-side rate; Wasserstein distance for clearance and speed change, against the ETH/UCY values for that scenario.

- Closer than Nav2: A3's distance to humans is smaller than B1's; the 95% bootstrap interval of the difference lies below zero.
- At least as close as Social Force: the interval of (A3 minus B2) includes zero or lies below it.
- No lower minimum distance: paired Wilcoxon across seeds, A3 vs B1 and A3 vs B2, shows A3 is not significantly lower.

## H2: features and history

Phase 1 only. A1 vs A0, then A2 vs A1, paired by seed, on personal-space intrusions, minimum distance and potential trajectory intersections. Wilcoxon signed-rank tests, Holm correction across metrics and scenarios.

## H3: latency and the exit plan

Paired by seed: (a) A3 phase 2 vs A3 phase 1 shows worse metrics; (b) in phase 2, A3 with the exit plan on loses less than with it off. If latency is so short that (a) shows no loss, report H3 as not testable under these conditions.

## Decision layer (every SLM condition)

Median and 90th-percentile latency, valid-answer rate, side switches per encounter, how often the exit plan fires.

## Exclusions

A run is excluded only if the simulator or infrastructure crashed. Robot collisions, timeouts and odd behaviour are results, never exclusions. Every exclusion is listed with its reason.

## Minimum if behind schedule

B1, B2, A0 and A3 in both phases, plus A3 with the exit plan off, on 10 final seeds per scenario.
