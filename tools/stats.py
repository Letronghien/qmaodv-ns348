#!/usr/bin/env python3
"""stats.py -- seed-paired statistics of the QMAODV re-evaluation (experiments E0-E6).

Unit of analysis = seed. For every cell (experiment x channel x N) and comparison A - B:
mean difference (points), bootstrap 95 % CI (10 000 resamples), exact two-sided Wilcoxon (zeros dropped),
Holm within the family (metric x experiment x channel, over N and reference protocols), TOST +-2 points
(two one-sided t tests at 0.05 = 90 % CI inside +-2).

  python3 tools/stats.py data/runs.csv.gz        # or a runs.csv produced by run_experiments.py --collect
Tables are written to ~/qmaodv-work/results/qmaodv/ (created if missing).
"""
import json, sys
import numpy as np
import pandas as pd
from scipy import stats

RNG = np.random.default_rng(2026)
import os
RES = os.path.join(os.environ.get("PMQMSA_RESULTS", os.path.expanduser("~/qmaodv-work/results")), "qmaodv")
os.makedirs(RES, exist_ok=True)
df = pd.read_csv(sys.argv[1] if len(sys.argv) > 1 else os.path.join(RES, "runs.csv"))
df["ch"] = df["ch"].fillna("-")
df["fwdRx"] = df["dataForwardsPerRx"].astype(float)
df["hops"] = df["meanHops"].astype(float)
df["nonHeadPct"] = 100 * df["nonHead"].astype(float) / df["sel"].astype(float).replace(0, np.nan)
df["macDropPerRx"] = df["macDropData"].astype(float) / df["rx"].replace(0, np.nan)
df["txPerRx"] = df["dataTx"].astype(float) / df["rx"].replace(0, np.nan)


def ttl_drops(s):
    try:
        v = [int(x) for x in str(s).split(",")]
        return v[1] if len(v) > 1 else np.nan   # index 1 = DROP_TTL_EXPIRED
    except ValueError:
        return np.nan


df["ttlDrop"] = df["ipDrop"].map(ttl_drops)
for c in ("pdr1", "pdr2", "pdrE2E", "fwdPerRx1", "hop1Mean", "macTxPerRx1", "ipTxPerRx1", "ttlDrop1"):
    if c in df:
        df[c] = pd.to_numeric(df[c], errors="coerce")


def boot_ci(d, n=10000):
    if len(d) < 2:
        return (np.nan, np.nan)
    m = RNG.choice(d, (n, len(d)), replace=True).mean(1)
    return tuple(np.percentile(m, [2.5, 97.5]))


def wilcoxon_p(d):
    d = d[d != 0]
    if len(d) < 2:
        return 1.0
    return stats.wilcoxon(d, method="exact" if len(d) <= 25 else "auto").pvalue


def tost_p(d, eps=2.0):
    if len(d) < 3 or np.std(d, ddof=1) == 0:
        return 0.0 if abs(np.mean(d)) < eps else 1.0
    p1 = stats.ttest_1samp(d, -eps, alternative="greater").pvalue
    p2 = stats.ttest_1samp(d, eps, alternative="less").pvalue
    return max(p1, p2)


def holm(ps):
    ps = np.asarray(ps, float)
    o = np.argsort(ps)
    adj = np.empty_like(ps)
    run = 0
    for i, k in enumerate(o):
        run = max(run, (len(ps) - i) * ps[k])
        adj[k] = min(1.0, run)
    return adj


def paired(sub, a, b, metric):
    A = sub[sub.label == a].set_index("seed")[metric]
    B = sub[sub.label == b].set_index("seed")[metric]
    j = A.index.intersection(B.index)
    return (A[j] - B[j]).dropna().values


def compare(exp, metric, pairs, by=("ch", "nUav")):
    out = []
    sub = df[df.exp == exp]
    for keys, g in sub.groupby(list(by)):
        for a, b in pairs:
            d = paired(g, a, b, metric)
            if len(d) == 0:
                continue
            lo, hi = boot_ci(d)
            out.append({"exp": exp, **dict(zip(by, keys)), "metric": metric, "A": a, "B": b, "n": len(d),
                        "diff": d.mean(), "lo": lo, "hi": hi, "p": wilcoxon_p(d), "tost": tost_p(d)})
    r = pd.DataFrame(out)
    if len(r):
        extra = [c for c in by if c not in ("ch", "nUav", "perLot", "chainH")]
        r["fam"] = r["exp"] + "|" + r["metric"] + "|" + r["ch"].astype(str)
        for c in extra:
            r["fam"] = r["fam"] + "|" + r[c].astype(str)
        r["pHolm"] = r.groupby("fam")["p"].transform(lambda s: holm(s.values))
    return r


BY = {"E4": ("ch", "uplink", "perLot"), "E5": ("ch", "rate", "chainH")}
MET = {"E4": ("pdr1", "pdr2", "pdrE2E", "fwdPerRx1", "hop1Mean", "macTxPerRx1", "nonHeadPct", "ttlDrop1"),
       "E5": ("pdr", "hop1Mean", "macTxPerRx1", "ipTxPerRx1", "nonHeadPct", "ttlDrop1")}


def means(exp, metrics=("pdr", "nrl", "delay_ms", "fwdRx", "hops", "nonHeadPct", "txPerRx", "ttlDrop")):
    sub = df[df.exp == exp]
    by = list(BY.get(exp, ("ch", "nUav")))
    metrics = MET.get(exp, metrics)
    return sub.groupby(by + ["label"])[[m for m in metrics if m in sub]].mean().round(3)


if __name__ == "__main__":
    pd.set_option("display.width", 250, "display.max_rows", 500, "display.max_columns", 30)
    Q = "QMAODV"
    refs = [(Q, "AODV"), (Q, "AOMDV"), (Q, "PMAODV"), (Q, "Q-frozen"), (Q, "Q-g0")]
    res = []
    for e in ("E0", "E1", "E2", "E4", "E5"):
        if (df.exp == e).any():
            print(f"\n===== {e} means (20 seeds)")
            print(means(e))
            ms = {"E4": ("pdr1", "pdr2", "pdrE2E", "fwdPerRx1", "hop1Mean"), "E5": ("pdr", "hop1Mean", "macTxPerRx1")}
            rr = refs if e != "E0" else refs[:3]
            if e in ("E4", "E5"):
                rr = rr + [(Q, "DSDV")]
            for m in ms.get(e, ("pdr", "nrl", "fwdRx", "hops")):
                res.append(compare(e, m, rr, BY.get(e, ("ch", "nUav"))))
    if (df.exp == "E3").any():
        e4 = df[df.exp.isin(["E3", "E2"]) & (df.ch == "K1") & (df.nUav == 20)]
        print("\n===== E3 PDR (K1, N = 20)")
        print(e4[e4.label.str.startswith("QMAODV")].groupby("label")[["pdr", "nrl", "fwdRx"]].mean().round(2))
        e4 = e4.assign(exp="E3")
        base = e4[e4.label == Q]
        out = []
        for lab, g in e4[e4.label.str.startswith("QMAODV[")].groupby("label"):
            d = (g.set_index("seed")["pdr"] - base.set_index("seed")["pdr"]).dropna().values
            lo, hi = boot_ci(d)
            out.append({"variant": lab, "n": len(d), "diff": d.mean(), "lo": lo, "hi": hi, "p": wilcoxon_p(d)})
        o = pd.DataFrame(out)
        o["pHolm"] = holm(o.p.values)
        print(o.round(3))
        o.to_csv(os.path.join(RES, "E3_parameters.csv"), index=False)
    if (df.exp == "E6").any():
        e7 = df[df.exp == "E6"].copy()
        for c in ("aud_pathsPerRoute", "aud_multiPct", "aud_violations", "aud_headLoops"):
            e7[c] = pd.to_numeric(e7[c], errors="coerce")
        e7["cfg"] = "k" + e7["k"].astype(int).astype(str) + "d" + e7["d"].astype(int).astype(str)
        print("\n===== E6 means (route-set width: MaxPaths k x PrimAltPathLenDiff d)")
        print(e7.groupby(["ch", "nUav", "cfg", "label"])[["pdr", "nrl", "nonHeadPct", "aud_pathsPerRoute",
                                                          "aud_multiPct"]].mean().round(2).to_string())
        print("\nroute-table audit: violations", int(e7.aud_violations.sum()), "head loops", int(e7.aud_headLoops.sum()))
        out = []
        for (ch, n, lab), g in e7.groupby(["ch", "nUav", "label"]):
            base = g[g.cfg == "k3d1"].set_index("seed")["pdr"]
            for cfg, h in g[g.cfg != "k3d1"].groupby("cfg"):
                dd = (h.set_index("seed")["pdr"] - base).dropna().values
                lo, hi = boot_ci(dd)
                out.append({"ch": ch, "nUav": n, "label": lab, "cfg": cfg, "n": len(dd), "diff": dd.mean(), "lo": lo,
                            "hi": hi, "p": wilcoxon_p(dd), "tost": tost_p(dd)})
        o = pd.DataFrame(out)
        o["pHolm"] = o.groupby("label")["p"].transform(lambda x: holm(x.values))
        o.to_csv(os.path.join(RES, "E6_vs_default.csv"), index=False)
        print("\n===== E6: PDR change vs default k = 3, d = 1 (same protocol, paired by seed)")
        print(o.round(3).to_string(index=False))
        out2 = []
        for (cfg, ch, n), g in e7.groupby(["cfg", "ch", "nUav"]):
            for b in ("PMAODV", "AOMDV", "Q-frozen", "Q-g0"):
                dd = paired(g, Q, b, "pdr")
                if len(dd) == 0:
                    continue
                lo, hi = boot_ci(dd)
                out2.append({"cfg": cfg, "ch": ch, "nUav": n, "B": b, "diff": dd.mean(), "lo": lo, "hi": hi,
                             "p": wilcoxon_p(dd), "tost": tost_p(dd)})
        o2 = pd.DataFrame(out2)
        o2["pHolm"] = o2.groupby(["cfg", "ch"])["p"].transform(lambda x: holm(x.values))
        o2.to_csv(os.path.join(RES, "E6_qmaodv_vs.csv"), index=False)
        print("\n===== E6: QMAODV vs others within each (k, d)")
        print(o2.round(3).to_string(index=False))
    res = [r for r in res if len(r)]
    if not res:
        sys.exit(0)
    R = pd.concat(res, ignore_index=True)
    R.to_csv(os.path.join(RES, "compare.csv"), index=False)
    print("\n===== paired comparisons (pdr)")
    print(R[R.metric.isin(["pdr", "pdr1", "pdrE2E"])].round(3).to_string(index=False))
