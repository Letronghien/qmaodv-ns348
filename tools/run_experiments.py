#!/usr/bin/env python3
"""run_experiments.py -- the simulation experiments E0-E6 of the QMAODV re-evaluation on ns-3.48.

Every multipath protocol uses the aomdv module (ns-2.35 AOMDV port) and differs only in next-hop selection.
Seeds 401-420, 20 seed-paired runs per configuration, 9,400 runs in total.

  python3 tools/run_experiments.py --list
  python3 tools/run_experiments.py --exp E0 E1 E2 E3 E4 E5 E6 --jobs 8   # resumable
  python3 tools/run_experiments.py --collect     # -> ~/qmaodv-work/results/qmaodv/runs.csv
"""
import argparse, csv, hashlib, json, os, re, subprocess, sys, time
from concurrent.futures import ProcessPoolExecutor, as_completed

H = os.path.expanduser("~")
REPO = os.environ.get("PMQMSA_REPO", os.path.join(H, "qmaodv-ns348"))
WORK = os.environ.get("PMQMSA_HOME", os.path.join(H, "qmaodv-work"))
NS3 = os.environ.get("PMQMSA_NS3", os.path.join(WORK, "ns-3.48"))
RES = os.path.join(os.environ.get("PMQMSA_RESULTS", os.path.join(WORK, "results")), "qmaodv")
RAW = os.path.join(RES, "raw")
SEEDS = list(range(401, 421))

CHANNELS = {
    "K0": {"channel": "range"},
    "K1": {"channel": "fading", "nakagamiM": 10, "txPowerDbm": -1.9},
    "K2": {"channel": "fading", "txPowerDbm": -2.0},
}
# main scenario of the paper (Table II): GM 3-D, 1000 x 1000 m, 5-20 m/s, 80-120 m, 4 pkt/s per UAV -> station
MAIN = {"mobility": "gm", "area": 1000, "zMin": 80, "zMax": 120, "vmin": 5, "vmax": 20, "rate": 4,
        "simTime": 200, "warmup": 30, "bsPos": "center"}
# setting of the original QMAODV evaluation (what [4] states): 10 CBR flows of 512 B every 0.1 s, RWP 2-D
ORIG = {"mobility": "rwp", "area": 1000, "vmin": 1, "vmax": 20, "pause": 0, "traffic": "pairs", "nFlows": 10,
        "rate": 10, "startMax": 10, "simTime": 200, "warmup": 30}
# E4 application: agricultural monitoring by UAV teams (2 x 2 lots of 500 x 500 m, one team of g UAVs per lot;
# members -> team leader at 0.5 pkt/s, tier 2 leader -> station over the FANET or out of band), 
LOTS = {"topology": "lots", "lotsX": 2, "lotsY": 2, "lotSize": 500, "vmin": 5, "vmax": 15, "zMin": 50,
        "zMax": 80, "rate": 0.5, "bsPos": "edge", "simTime": 200, "warmup": 30}
# E5 chain: lattice of 3 rows x (h + 1) columns, 200 m x 150 m, height 60 m, 2 m/s random walk, 3 flows
CHAIN = {"topology": "chain", "chainRows": 3, "chainDx": 200, "chainDy": 150, "chainJitter": 20,
         "chainSpeed": 2, "zMax": 60, "simTime": 200, "warmup": 30}

PROTOCOLS = {  # label -> (module, --protocol, routing attributes)
    "AODV": ("aodv", "AODV", ""),
    "DSDV": ("dsdv", "DSDV", ""),
    "AOMDV": ("aomdv", "AOMDV", ""),
    "PMAODV": ("aomdv", "PMAODV", ""),
    "QMAODV": ("aomdv", "QMAODV", ""),
    "Q-frozen": ("aomdv", "QMAODV", "Alpha0=0"),       # Q stays at Q0 = normalised 1/HC: epsilon-greedy on hop count
    "Q-g0": ("aomdv", "QMAODV", "Gamma=0"),           # no bootstrap: Q = moving average of the reward
}
BASE4 = ["AODV", "AOMDV", "PMAODV", "QMAODV"]
P6 = BASE4 + ["Q-frozen", "Q-g0"]
PARAMS = {  # E3: one change at a time around the default (alpha 0.5, gamma 0.9, eps0 0.5, w 0.6/0.4)
    "a0.1": "Alpha0=0.1", "a0.9": "Alpha0=0.9", "g0.5": "Gamma=0.5", "e0.1": "Epsilon0=0.1",
    "e0.3": "Epsilon0=0.3", "w0.8": "RewardW1=0.8;RewardW2=0.2", "w0.4": "RewardW1=0.4;RewardW2=0.6",
}


def R(label, params, attrs=None, tag=None):
    mod, proto, a = PROTOCOLS[label]
    return {"label": tag or label, "base": label, "mod": mod, "proto": proto,
            "attrs": attrs if attrs is not None else a, "params": params}


def experiments():
    E = {}
    E["E0"] = [R(p, {**ORIG, "nUav": n}) for p in BASE4 for n in (10, 15, 20, 25)]
    E["E1"] = [R(p, {**MAIN, **CHANNELS["K0"], "ch": "K0", "nUav": n}) for p in P6 for n in (10, 20, 30, 40)]
    E["E2"] = [R(p, {**MAIN, **CHANNELS[k], "ch": k, "nUav": n}) for p in P6 for k in ("K1", "K2")
               for n in (20, 40)]
    E["E3"] = [R("QMAODV", {**MAIN, **CHANNELS["K1"], "ch": "K1", "nUav": 20}, a, "QMAODV[" + t + "]")
               for t, a in PARAMS.items()]
    P7 = ["AODV", "AOMDV", "DSDV", "PMAODV", "QMAODV", "Q-frozen", "Q-g0"]
    E["E4"] = [R(p, {**LOTS, **CHANNELS["K1"], "ch": "K1", "perLot": g, "uplink": u})
               for p in P7 for u in ("oob", "fanet") for g in (6, 9, 12)]
    E["E4"] += [R(p, {**LOTS, **CHANNELS["K2"], "ch": "K2", "perLot": g, "uplink": "fanet"})
                for p in P7[:5] for g in (6, 9, 12)]
    P6c = ["AODV", "AOMDV", "DSDV", "PMAODV", "QMAODV", "Q-frozen"]
    E["E5"] = [R(p, {**CHAIN, **CHANNELS[k], "ch": k, "chainH": h, "rate": r})
               for p in P6c for k, r in (("K1", 2), ("K1", 4), ("K2", 2)) for h in (1, 2, 3, 4)]
    # E6 width of the route set (all cases): MaxPaths k = 2, 3, 4 x PrimAltPathLenDiff d = 1, 2, 3 on the cells of
    # E1/E2; k = 3, d = 1 repeats the default (same numbers as E1/E2) so that every cell carries the route-table audit
    P5 = ["AOMDV", "PMAODV", "QMAODV", "Q-frozen", "Q-g0"]
    cells = [("K0", 20), ("K0", 40), ("K1", 20), ("K1", 40), ("K2", 20), ("K2", 40)]
    E["E6"] = []
    for p in P5:
        base = PROTOCOLS[p][2]
        for ch, n in cells:
            for k in (2, 3, 4):
                for dd in (1, 2, 3):
                    a = ";".join(x for x in (base, f"MaxPaths={k}", f"PrimAltPathLenDiff={dd}") if x)
                    E["E6"].append(R(p, {**MAIN, **CHANNELS[ch], "ch": ch, "nUav": n, "k": k, "d": dd}, a))
    return E


SIM_ONLY = {"ch", "k", "d"}
AUDIT_EXPS = {"E6"}   # AOMDV_AUDIT=10: route-table audit every 10 s (read-only, results unchanged)


def key(r, s):
    blob = json.dumps({"l": r["label"], "a": r["attrs"], "x": r["params"]}, sort_keys=True)
    return f"{r['label'].replace('[', '_').replace(']', '')}_{hashlib.sha1(blob.encode()).hexdigest()[:10]}_s{s}"


def command(r, s):
    cmd = [os.path.join(NS3, "build", "scratch", f"ns3.48-pmqmsa-scenario-{r['mod']}-optimized"),
           f"--protocol={r['proto']}", f"--run={s}"]
    cmd += [f"--{k}={v}" for k, v in sorted(r["params"].items()) if k not in SIM_ONLY]
    if r["attrs"]:
        cmd.append(f"--routingAttrs={r['attrs']}")
    return cmd


CSV_RE = re.compile(r"^[A-Za-z0-9+-]+,\d+,")


def done(path):
    try:
        with open(path) as f:
            return any(CSV_RE.match(l) for l in f)
    except OSError:
        return False


def run_one(r, s, exp, rev):
    path = os.path.join(RAW, key(r, s) + ".txt")
    cmd = command(r, s)
    t0 = time.time()
    env = {**os.environ, "FANET_DIAG": "1"}
    if exp in AUDIT_EXPS and r["mod"] == "aomdv":
        env["AOMDV_AUDIT"] = "10"
    p = subprocess.run(cmd, cwd=NS3, capture_output=True, text=True, env=env)
    meta = {"label": r["label"], "base": r["base"], "attrs": r["attrs"], "seed": s, "exp": exp, **r["params"]}
    with open(path + ".tmp", "w") as f:
        f.write(f"# CMD {' '.join(cmd)}\n# COMMIT {rev}\n# WALL {time.time() - t0:.1f}\n")
        f.write(f"# PARAMS {json.dumps(meta, sort_keys=True)}\n")
        f.write(p.stdout)
        if p.returncode:
            f.write(f"# EXIT {p.returncode}\n{p.stderr[-2000:]}")
    os.replace(path + ".tmp", path)
    return p.returncode == 0 and done(path)


def commit():
    try:
        return subprocess.run(["git", "-C", REPO, "rev-parse", "--short", "HEAD"], capture_output=True,
                              text=True).stdout.strip()
    except OSError:
        return "unknown"


def kv(line):
    return dict(x.split("=", 1) for x in line.split()[2:] if "=" in x)


def collect():
    rows = []
    for fn in sorted(os.listdir(RAW)):
        if not fn.endswith(".txt"):
            continue
        meta, std, diag, aq, agri, path, aud, csvl, wall = {}, {}, {}, {}, {}, {}, {}, None, None
        for l in open(os.path.join(RAW, fn)):
            if l.startswith("# PARAMS "):
                meta = json.loads(l[9:])
            elif l.startswith("# WALL "):
                wall = float(l.split()[2])
            elif l.startswith("# STD "):
                std = kv(l)
            elif l.startswith("# DIAG "):
                diag = kv(l)
            elif l.startswith("# AQSTAT "):
                aq = kv(l)
            elif l.startswith("# AGRI "):
                agri = kv(l)
            elif l.startswith("# PATH "):
                path = kv(l)
            elif l.startswith("# AOMDV-AUDIT "):
                aud = kv(l)
            elif CSV_RE.match(l):
                csvl = l.strip().split(",")
        if not csvl:
            continue
        row = {**{k: meta.get(k) for k in ("exp", "label", "base", "attrs", "seed", "nUav", "ch", "perLot",
                                            "uplink", "chainH", "rate", "k", "d")},
               "tx": int(csvl[5]), "rx": int(csvl[6]), "pdr": float(csvl[7]), "delay_ms": float(csvl[8]),
               "ctrl": int(csvl[10]), "nrl": float(csvl[11]), "wall": wall}
        for k in ("dataTx", "dataForwards", "dataForwardsPerRx"):
            row[k] = std.get(k)
        row["meanHops"] = diag.get("meanHops")
        row["macDropData"] = diag.get("macDropData")
        row["ipDrop"] = diag.get("ipDrop")
        row["hopHist"] = diag.get("hopHist")
        for k in ("sel", "nonHead", "qUpd", "explore", "epsMean"):
            row[k] = aq.get(k)
        for k in ("pdr1", "pdr2", "pdrE2E", "delay1MeanMs", "delayE2EMeanMs", "fwdPerRx1", "fwdPerRxE2E", "nrl1",
                  "nrlE2E"):
            row[k] = agri.get(k)
        for k in ("hop1Mean", "hop2Mean", "macTxPerIpTx1", "macTxPerRx1", "ipTxPerRx1", "ttlDrop1", "ttlDrop2"):
            row[k] = path.get(k)
        for k in ("pathsPerRoute", "multiPct", "hopSpread", "violations", "headLoops", "altInserted", "lossWithBackup",
                  "lossAllPaths"):
            row["aud_" + k] = aud.get(k)
        rows.append(row)
    out = os.path.join(RES, "runs.csv")
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"{len(rows)} runs -> {out}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--exp", nargs="*", default=[])
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    ap.add_argument("--seeds", default="")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--collect", action="store_true")
    ap.add_argument("--max", type=int, default=0, help="stop after this many new runs")
    a = ap.parse_args()
    os.makedirs(RAW, exist_ok=True)
    E = experiments()
    if a.list:
        for e, rs in E.items():
            print(e, len(rs), "configs x", len(SEEDS), "=", len(rs) * len(SEEDS))
        return
    if a.collect:
        collect()
        return
    seeds = SEEDS if not a.seeds else [int(x) for x in a.seeds.split(",")]
    todo = []
    for s in seeds:              # seed-major: every config gets its seeds evenly as the batch grows
        for e in a.exp:
            for r in E[e]:
                if not done(os.path.join(RAW, key(r, s) + ".txt")):
                    todo.append((r, s, e))
    if a.max:
        todo = todo[:a.max]
    rev = commit()
    print(f"{len(todo)} runs to do", flush=True)
    t0, ok = time.time(), 0
    with ProcessPoolExecutor(a.jobs) as ex:
        fs = [ex.submit(run_one, r, s, e, rev) for r, s, e in todo]
        for i, f in enumerate(as_completed(fs), 1):
            ok += f.result()
            if i % 10 == 0 or i == len(fs):
                print(f"{i}/{len(fs)} ok={ok} {time.time() - t0:.0f}s", flush=True)


if __name__ == "__main__":
    main()
