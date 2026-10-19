# Human reference: ETH/UCY (T1.11, T2.5, T2.6)

Owner: member_4. Reviewer: member_2.

1. **Download** the ETH (ETH, Hotel) and UCY (Zara, University) scenes through OpenTraj (https://github.com/crowdbotp/OpenTraj) or SocNavBench (https://github.com/CMU-TBD/SocNavBench) into `human_ref/raw/` (git-ignored). Never edit raw files.
2. **Load** each into one table `scene, person, t, x, y`. Record units and frame rate per file below.
3. **Extract encounters** (T2.5): pairs that come close; classify with `encounters.classify`; drop pairs walking together and pairs with a third person close by; measure with `encounters.measure` over the short window around closest approach.
4. **Robot runs** (T2.6) use the exact same `encounters.measure` on simulation logs.

All thresholds (closeness, angle limits, window length, group filter) go in `DECISIONS.md` before looking at results.

## Files and units

| Scene | File | Units | Frame rate | Notes |
| --- | --- | --- | --- | --- |
| ETH | | | | |
| Hotel | | | | |
| Zara | | | | |
| University | | | | |

## Hand check (30 encounters per scenario)

| Scenario | Checked | Wrong | Error rate |
| --- | --- | --- | --- |
| Same direction | | | |
| Opposite direction | | | |
