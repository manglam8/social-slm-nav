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

## ETH/UCY source files (T1.11)

OpenTraj commit 97ec1d5e1b579f26febeaa9083705952deac338a, sparse checkout of obsmat/H/groups/info files only.
Loader: `python3 human_ref/load_ethucy.py` writes `human_ref/derived/ethucy.csv` (scene, person, t, x, y) and one track plot per scene.

| Scene | File | Units | Video fps | Frames per annotation | Time step |
| --- | --- | --- | --- | --- | --- |
| eth | ETH/seq_eth/obsmat.txt | m | 15 (derived) | 6 | 0.4 s |
| hotel | ETH/seq_hotel/obsmat.txt | m | 25 | 10 | 0.4 s |
| zara01 | UCY/zara01/obsmat.txt | m | 25 | 10 | 0.4 s |
| zara02 | UCY/zara02/obsmat.txt | m | 25 | 10 | 0.4 s |
| univ | UCY/students03/obsmat.txt | m | 25 | 10 | 0.4 s |

The 0.4 s step is stated in the ETH info.txt files and checked by the loader against each file's velocity columns.
ETH's 15 fps follows from 0.4 s per annotation and 6 frames per annotation. obsmat columns: frame, person, x, z, y, vx, vz, vy (z unused).
Metres come from the dataset authors' homographies; absolute scale cannot be checked here beyond walking speeds.
Univ has one gap (one person is missing one sample). Its median speed is lower than the other scenes; T2.5's standing-person filter matters most there.
Not used: students001 and zara03 (4-column files with no frame-rate info), students003.txt (disagrees with obsmat after a best-fit affine transform), biwi_eth_10fps.txt (displacement per step does not match info.txt timing).

## Encounters (T2.5)

    python3 human_ref/human_encounters.py --handcheck

Writes `derived/encounters_human.csv` (git-ignored) and two hand-check sheets, `derived/handcheck_same.png` and
`derived/handcheck_opposite.png` (30 random encounters each). The rule is `encounters.find_encounter`, shared with
the robot analysis. Zara01, Zara02 and Univ are mirrored in the source data; `human_encounters.py` negates their y
(evidence in DECISIONS.md, T2.5). `python3 analysis/report.py` then adds `h1.csv` and `fig_h1_vs_humans.png`.

First extraction (Nov 22): 349 encounters, 101 same direction and 248 head-on.
