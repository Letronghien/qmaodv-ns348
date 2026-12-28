# qmaodv-ns348 — re-evaluating QMAODV for UAV networks on ns-3.48

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.25718320.svg)](https://doi.org/10.5281/zenodo.25718320)

Code, scripts and per-run results of the paper

> T.-H. Le, "Re-Evaluating the Multipath Routing Protocol QMAODV for UAV Networks on ns-3.48: Analysis of
> the Learning Mechanism and Performance Limits," submitted to the *Journal of Communications*.

QMAODV is a multipath routing protocol for flying ad hoc networks (FANETs) that selects next hops with tabular
Q-learning driven by MAC acknowledgements and one-hop delay. This repository re-implements it on ns-3.48 and
evaluates it against AODV, AOMDV, PMAODV, DSDV and two learning controls in 9,400 seed-paired simulation runs.

## Contents

| Path | Content |
|---|---|
| `src/aomdv/` | ns-3 module `aomdv`: route discovery and maintenance ported from the AOMDV module of ns-2.35 (node-disjoint variant), shared by all multipath protocols; the next-hop selection rules (attribute `PathSelection`) |
| `scratch/pmqmsa-scenario-{aomdv,aodv,dsdv}.cc` | simulation programs (one per routing module) |
| `scratch/pmqmsa-core.h`, `pmqmsa-channel.h` | scenario body: mobility, traffic, channels K0/K1/K2, team and chain topologies, metrics |
| `scratch/pmqmsa-aomdv-presets.h` | protocol presets (AOMDV, PMAODV, QMAODV) |
| `scratch/pmqmsa-linkcal.cc` | two-node link test used to calibrate the transmit powers of K1 and K2 |
| `ns3-patches/` | one patch to ns-3.48 (energy model, behaviour unchanged unless enabled) |
| `tools/` | `setup-ns3.sh`, `build.sh`, `run_experiments.py`, `stats.py`, `qcheck.py` + `qcheck.patch` |
| `data/runs.csv.gz` | one row per simulation run (9,400 rows) |

## Protocols

All multipath protocols share **one** route discovery and maintenance core and differ **only** in how a node
chooses the next hop of a data packet among its valid routes.

| Paper | Label in `data/runs.csv.gz` | Preset / attributes | Next-hop selection |
|---|---|---|---|
| AOMDV | `AOMDV` | `AOMDV` | head route until it becomes invalid (as ns-2.35) |
| PMAODV-3 | `PMAODV` | `PMAODV` | random valid route with p ∝ 1/hop count, per packet |
| QMAODV | `QMAODV` | `QMAODV` | ε-greedy on a Q table; reward 0.6·ACK + 0.4/(1 + δ/1 ms); α 0.5, γ 0.9 |
| FQ (frozen Q) | `Q-frozen` | `QMAODV` + `Alpha0=0` | as QMAODV, Q never updated |
| Q γ=0 | `Q-g0` | `QMAODV` + `Gamma=0` | as QMAODV without bootstrapping |
| AODV, DSDV | `AODV`, `DSDV` | ns-3.48 modules | single-path references |

## Experiments

| Label | Content | Runs |
|---|---|---|
| E0 | close to the original study: 2-D Random Waypoint, 10 CBR flows between UAV pairs, N = 10/15/20/25 | 320 |
| E1 | density: 3-D Gauss–Markov, traffic to a central station, channel K0, N = 10/20/30/40 | 480 |
| E2 | channel: K1 and K2, N = 20/40 | 480 |
| E3 | parameters: QMAODV with one parameter changed (α, γ, ε₀, w₁/w₂), K1, N = 20 | 140 |
| E4 | team-based agricultural monitoring: 2 × 2 plots, g = 6/9/12 UAVs per team | 1,140 |
| E5 | chain: 3 × (h + 1) grid, h = 1–4 | 1,440 |
| E6 | route-set width: MaxPaths k = 2/3/4 × PrimAltPathLenDiff d = 1/2/3, route-table snapshots | 5,400 |

Every configuration runs with the seeds 401–420; with the same seed, all protocols share the same mobility
trajectories and traffic schedules.

## Recomputing the statistics from the published results

Requires Python 3 with numpy, pandas and scipy.

```bash
python3 tools/stats.py data/runs.csv.gz
```

The script prints the means of every cell and the seed-paired comparisons (mean difference, 95 % bootstrap
interval, exact Wilcoxon test, Holm correction within each family, TOST equivalence with a ±2-point margin) and
writes the comparison tables to `~/qmaodv-work/results/qmaodv/`.

## Re-running the simulations

Requirements: Linux, a C++20 tool chain and CMake for ns-3.48, git, Python 3 as above. A run with N = 40 takes
about 40–50 s on one core; all 9,400 runs take about one day on 8 cores.

```bash
git clone https://github.com/Letronghien/qmaodv-ns348.git ~/qmaodv-ns348
JOBS=8 bash ~/qmaodv-ns348/tools/setup-ns3.sh     # ns-3.48 in ~/qmaodv-work/ns-3.48, patch, link, build
JOBS=8 bash ~/qmaodv-ns348/tools/build.sh         # rebuild + smoke run
```

The smoke run must print `QMAODV,20,20,4,401,13600,3002,22.0735,...` on ns-3.48. Then:

```bash
cd ~/qmaodv-ns348
python3 tools/run_experiments.py --list
python3 tools/run_experiments.py --exp E0 E1 E2 E3 E4 E5 E6 --jobs 8   # resumable
python3 tools/run_experiments.py --collect     # -> ~/qmaodv-work/results/qmaodv/runs.csv
python3 tools/stats.py ~/qmaodv-work/results/qmaodv/runs.csv
```

Raw outputs are kept in `~/qmaodv-work/results/qmaodv/raw/` (one text file per run, with the command line).
All paths can be changed through the variables of `tools/env.sh`.

## Implementation check V3

`tools/qcheck.py` reruns 18 configurations with read-only logging of every Q update (`tools/qcheck.patch`),
verifies that they reproduce the batch results exactly and recomputes every update offline:

```bash
git apply tools/qcheck.patch && bash tools/build.sh
python3 tools/qcheck.py --jobs 6               # -> ~/qmaodv-work/results/qcheck/qcheck_report.txt
git checkout src/aomdv/model/aomdv-routing-protocol.cc
```

## Licence and citation

GPL-2.0-only (see `LICENSE`), as ns-3. If you use this code or data, please cite the paper above and the
software archive:

> T.-H. Le, "qmaodv-ns348: Re-evaluating the multipath routing protocol QMAODV for UAV networks on ns-3.48,"
> version 1.0.1, Zenodo, 2026. doi: [10.5281/zenodo.25718320](https://doi.org/10.5281/zenodo.25718320)
