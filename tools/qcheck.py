#!/usr/bin/env python3
"""qcheck.py -- read-only check V3 of the QMAODV learning path (Section III-A of the paper).

Needs the QCHECK instrumentation (tools/qcheck.patch applied to src/aomdv, default off) and the raw outputs of
run_experiments.py in ~/qmaodv-work/results/qmaodv/raw (to verify that the instrumented runs are bit-identical).

  git apply tools/qcheck.patch && bash tools/build.sh
  python3 tools/qcheck.py --jobs 6     # 18 runs (experiments E1, E2, E5; seeds 401-403), then the report
  python3 tools/qcheck.py --report     # report only
  git checkout src/aomdv/model/aomdv-routing-protocol.cc
Output: ~/qmaodv-work/results/qcheck/qcheck_report.txt (+ raw/*.txt, raw/*.trace.csv)
"""
import argparse, csv, importlib.util, os, subprocess, sys, time
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor, as_completed

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("runexp", os.path.join(HERE, "run_experiments.py"))
H = importlib.util.module_from_spec(spec)
spec.loader.exec_module(H)
OUT = os.path.join(os.path.dirname(H.RES), "qcheck")
RAWQ = os.path.join(OUT, "raw")
SEEDS = [401, 402, 403]


def runs():
    E = H.experiments()
    sel = []
    for e, ok in (("E1", lambda r: r["params"].get("nUav") == 40),
                  ("E2", lambda r: r["params"].get("ch") == "K2" and r["params"].get("nUav") == 40),
                  ("E5", lambda r: r["params"].get("ch") == "K2" and r["params"].get("chainH") == 3 and r["params"].get("rate") == 2)):
        for r in E[e]:
            if r["label"] in ("QMAODV", "Q-frozen") and ok(r):
                sel.append((e, r))
    return sel


def csv_line(path):
    try:
        for l in open(path):
            if H.CSV_RE.match(l):
                return l.strip()
    except OSError:
        pass
    return None


def run_one(e, r, s):
    k = H.key(r, s)
    out = os.path.join(RAWQ, k + ".txt")
    env = {**os.environ, "FANET_DIAG": "1", "QCHECK": "1", "QCHECK_TRACE": os.path.join(RAWQ, k + ".trace.csv"),
           "QCHECK_MAX": "20000"}
    p = subprocess.run(H.command(r, s), cwd=H.NS3, capture_output=True, text=True, env=env)
    with open(out, "w") as f:
        f.write(f"# EXP {e} LABEL {r['label']} SEED {s} KEY {k}\n")
        f.write(p.stdout)
        if p.returncode:
            f.write(f"# EXIT {p.returncode}\n{p.stderr[-2000:]}")
    return p.returncode == 0


def kv(line):
    return {a: b for a, b in (x.split("=", 1) for x in line.split()[2:] if "=" in x)}


def report():
    lines = []
    pr = lambda *a: lines.append(" ".join(str(x) for x in a))
    agg = defaultdict(lambda: defaultdict(float))
    same = diff = missing = 0
    maxErrR = maxErrQ = 0.0
    nTrace = 0
    reasons = {0: "FAILED_ENQUEUE", 1: "EXPIRED_LIFETIME", 2: "REACHED_RETRY_LIMIT", 3: "QOS_OLD_PACKET", 7: "other"}
    for e, r in runs():
        for s in SEEDS:
            k = H.key(r, s)
            qf = os.path.join(RAWQ, k + ".txt")
            a, b = csv_line(qf), csv_line(os.path.join(H.RAW, k + ".txt"))
            if b is None:
                missing += 1
            elif a == b:
                same += 1
            else:
                diff += 1
                pr("DIFF", k, "\n  qcheck:", a, "\n  batch: ", b)
            cell = (e, r["label"])
            for l in open(qf):
                if l.startswith("# QCHECK "):
                    for x, v in kv(l).items():
                        if x.startswith("drop"):
                            n, dly, rw = v.split("/")
                            agg[cell][x + ":n"] += float(n)
                            agg[cell][x + ":delay"] += float(n) * float(dly.split("=")[1])
                            agg[cell][x + ":r"] += float(n) * float(rw.split("=")[1])
                        elif x == "greedyPickTxMean":
                            agg[cell]["pickTxSum"] += float(v) * float(kv(l)["greedy"])
                        else:
                            agg[cell][x] += float(v)
            tf = os.path.join(RAWQ, k + ".trace.csv")
            if os.path.exists(tf):
                for t in csv.DictReader(open(tf)):
                    nTrace += 1
                    w1, w2, tau = float(t["w1"]), float(t["w2"]), float(t["tau"])
                    al, ga = float(t["alpha"]), float(t["gamma"])
                    rr = w1 * int(t["acked"]) + w2 / (1.0 + float(t["delay"]) / tau)
                    qa = (1 - al) * float(t["qBefore"]) + al * (rr + ga * float(t["maxQ"]))
                    maxErrR = max(maxErrR, abs(rr - float(t["r"])))
                    maxErrQ = max(maxErrQ, abs(qa - float(t["qAfter"])))
    pr(f"Bit-identical CSV vs the batch: {same} same, {diff} different, {missing} without a batch file")
    pr(f"Offline recomputation of {nTrace} traced updates: max |r - r_logged| = {maxErrR:.3g}, "
       f"max |Q_after - Q_logged| = {maxErrQ:.3g}")
    for cell, v in agg.items():
        g = max(v["greedy"], 1); f = max(v["fb"], 1); d = max(v["decisions"], 1)
        pr(f"\n{cell[0]} {cell[1]} (3 seeds)")
        pr(f"  decisions with >=2 routes {v['decisions']:.0f}; exploration share {v['explore'] / d:.3f}")
        pr(f"  greedy decisions {v['greedy']:.0f}: pick not a minimum-hop route {100 * v['greedyNotMinHc'] / g:.1f}%; "
           f"pick is the most-updated entry {100 * v['greedyMostUpdated'] / g:.1f}%; mean updates of the pick "
           f"{v['pickTxSum'] / g:.1f}")
        pr(f"  feedback {v['fb']:.0f}: ACK {100 * v['fbAck'] / f:.1f}%, drop {100 * v['fbDrop'] / f:.1f}%; "
           f"no route {100 * v['fbNoRoute'] / f:.2f}%, next hop no longer in the route {100 * v['fbNoPath'] / f:.2f}%, "
           f"frame sent before the current path generation {100 * v['fbStale'] / f:.3f}%, entry of an older "
           f"generation {100 * v['fbBornMismatch'] / f:.2f}%; control frames carrying the tag {v['ctrlTagged']:.0f}")
        for i, nm in reasons.items():
            n = v.get(f"drop{i}:n", 0)
            if n:
                pr(f"  drop {nm}: {n:.0f} ({100 * n / f:.2f}% of feedback), mean delay "
                   f"{v[f'drop{i}:delay'] / n:.2f} ms, mean reward {v[f'drop{i}:r'] / n:.3f}")
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, "qcheck_report.txt"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    ap.add_argument("--report", action="store_true")
    a = ap.parse_args()
    os.makedirs(RAWQ, exist_ok=True)
    if not a.report:
        todo = [(e, r, s) for e, r in runs() for s in SEEDS]
        print(f"{len(todo)} runs", flush=True)
        t0 = time.time()
        with ProcessPoolExecutor(a.jobs) as ex:
            fs = [ex.submit(run_one, e, r, s) for e, r, s in todo]
            for i, f in enumerate(as_completed(fs), 1):
                print(f"{i}/{len(fs)} ok={f.result()} {time.time() - t0:.0f}s", flush=True)
    report()


if __name__ == "__main__":
    main()
