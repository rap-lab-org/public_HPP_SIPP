#!/usr/bin/env -S pixi run python
"""Target-count scalability: ours with w=0 (no heuristic), 1 and 2.

    ./python/expr_scale.py prepare   # generate instances
    ./python/expr_scale.py run       # run both planners over them

Instances go to data/<domain>-scale/, a separate tree, so nothing under
data/<domain>/ is written to. Results go to ./scale-lorr-output.

numt is run small to large. When a baseline -- one (method, w) pair -- drops to
GIVE_UP success on some numt, it is skipped on every larger numt within that
(domain, cate), leaving other baselines and other categories untouched.
"""
import argparse
import os
import subprocess
from itertools import product
from pathlib import Path

import gen_lorr

CURDIR = Path(__file__).parent.resolve()

DOMAINS = {
    "random-32": "./data/random-32/random-32-32-10.map",
    "maze-32": "./data/maze-32/maze-32-32-4.map",
}
# "even" target spread is gen_lorr's "random" task pattern
CATES = ["cluster", "random"]
# One target pool per group: gen_lorr sizes it as max(group) + 4, so [12, 16, 20]
# asks for 24 — the pool the existing experiments used, under the same seed 0.
# Later groups get their own, larger pool and are self-consistent within a group.
NUMTS = [
    [12, 16, 20], 
    [24, 28, 32, 36]
]
# sorted: the give-up rule below relies on numt being visited small to large
NUMT = sorted(t for g in NUMTS for t in g)
WEIGHTS = [1.0, 2.0, 0.0]
NINST = 100
NOBST = 100
TW = 100
TLE = 120.0
OUTDIR = "./scale-lorr-output"
# once a baseline's success rate at some numt drops to this, it is not run on any
# larger numt in that (domain, cate). A baseline is one (method, w) pair, so
# ours w=2 keeps going after ours w=1 gives up, and each cate is judged alone.
GIVE_UP = 0.10

HEADER = {
    "ours": "map,inst,n_gen,n_expd,rt_init,rt_search,rt_tot,cost,n_pruned,n_heur",
    # "mla": "map,inst,expd,gen,cost,runtime,dijtime,tsptime,searchtime,status",
}


def datadir(domain: str) -> str:
    return f"./data/{domain}-scale"


def instfile(domain: str, cate: str, t: int, i: int) -> str:
    return f"{datadir(domain)}/lorr-instances/{cate}-{NOBST}-{t}-{i}.json"


def prepare():
    for domain, cate in product(DOMAINS, CATES):
        for group in NUMTS:
            gen_lorr.gen(
                DOMAINS[domain],
                NINST,
                NOBST,
                datadir(domain),
                group,
                seed=0,
                tw=TW,
                taskpattern=cate,
            )


def run_one(method: str, mapfile: str, inst: str, w: float) -> str:
    domain = mapfile.split("/")[-2]
    outfile = f"{OUTDIR}/{method}/{domain}/{Path(inst).stem}-{w}.out"
    os.makedirs(os.path.dirname(outfile), exist_ok=True)
    # a leftover .out from an earlier run would be read back as this run's result
    Path(outfile).unlink(missing_ok=True)

    if method == "ours":
        cmd = [f"{CURDIR}/../build/api", "-m", mapfile, "-i", inst,
               "-o", outfile, "-H", "MST", "-w", w, "-T", TLE]
    else:
        # run_cmp has no time limit flag, so the subprocess timeout is the only one
        cmd = [f"{CURDIR}/../build/run_cmp", "-m", mapfile, "-i", inst,
               "-o", outfile, "-s", "tsp", "-w", int(w)]
    cmd = [str(c) for c in cmd]
    print(">>", " ".join(cmd))
    try:
        subprocess.run(cmd, timeout=TLE * 2)
    except subprocess.TimeoutExpired:
        print("TIMEOUT", method, inst, w)
        return ""

    if not Path(outfile).exists():
        return ""
    lines = open(outfile).readlines()
    # line 0 is the header the planner writes; line 1 is the result row
    return lines[1].strip() if len(lines) > 1 else ""


def is_success(method: str, res: str) -> bool:
    """A solved instance within the limit — the criterion run_expr.py reports on.

    A row exists for some failures too: `ours` writes a garbage cost when it hits
    -T, so cost alone is not enough.
    """
    c = res.split(",")
    if len(c) < 10:
        return False
    if method == "ours":  # ...,rt_tot,cost,...
        return float(c[7]) > 0 and float(c[6]) < TLE
    return float(c[4]) > 0 and c[9] == "OK"  # ...,cost,...,status


def scan_csvs():
    """(next instance index per cell, success count per (method, cell)).

    A failed run writes no row, so an absent row means "failed" or "never ran"
    and the two cannot be told apart. Taking the highest index present and
    continuing after it never skips an instance that was never attempted; at
    worst it redoes a tail of failures. Success counts come back too, so a
    resumed run judges the give-up rule on the whole cell, not just its tail.
    """
    seen, succ = {}, {}
    for m in HEADER:
        path = f"{OUTDIR}/{m}.csv"
        if not os.path.exists(path):
            continue
        with open(path) as f:
            next(f, None)  # header
            for line in f:
                c = line.rstrip("\n").split(",")
                if len(c) < 14:
                    continue
                cell = (c[0], c[1], int(c[2]), float(c[3]))
                i = int(Path(c[5]).stem.rsplit("-", 1)[1])
                seen[cell] = max(seen.get(cell, -1), i)
                if is_success(m, ",".join(c[4:])):
                    succ[(m, cell)] = succ.get((m, cell), 0) + 1
    return {k: v + 1 for k, v in seen.items()}, succ


def run(cont: bool = False):
    missing = [
        instfile(d, c, t, i)
        for d, c, t in product(DOMAINS, CATES, NUMT)
        for i in range(NINST)
        if not os.path.exists(instfile(d, c, t, i))
    ]
    assert not missing, (
        f"{len(missing)} instance files absent, first is {missing[0]}. "
        "Run 'prepare' first."
    )

    os.makedirs(OUTDIR, exist_ok=True)
    nxt, succ = scan_csvs() if cont else ({}, {})
    if cont:
        print("resuming: %d cells already have rows, %d instances skipped"
              % (len(nxt), sum(nxt.values())))

    csv = {}
    for m, head in HEADER.items():
        path = f"{OUTDIR}/{m}.csv"
        fresh = not (cont and os.path.exists(path))
        csv[m] = open(path, "w" if fresh else "a")
        if fresh:
            csv[m].write(f"domain,cate,numt,w,{head}\n")

    dead = set()  # (method, domain, cate, w) that gave up on larger numt
    for domain, cate, t, w in product(DOMAINS, CATES, NUMT, WEIGHTS):
        cell = (domain, cate, t, w)
        live = [m for m in HEADER if (m, domain, cate, w) not in dead]
        if not live:
            continue

        for i in range(nxt.get(cell, 0), NINST):
            inst = instfile(domain, cate, t, i)
            for m in live:
                res = run_one(m, DOMAINS[domain], inst, w)
                if res:
                    csv[m].write(f"{domain},{cate},{t},{w},{res}\n")
                    csv[m].flush()
                    if is_success(m, res):
                        succ[(m, cell)] = succ.get((m, cell), 0) + 1

        # numt ascends, so giving up here skips every larger numt for this
        # baseline in this (domain, cate) and nothing else
        for m in live:
            rate = succ.get((m, cell), 0) / NINST
            if rate <= GIVE_UP:
                dead.add((m, domain, cate, w))
                print("give up: %s w=%s on (%s, %s) at numt=%d, success %.0f%%"
                      " <= %.0f%% -- skipping larger numt"
                      % (m, w, domain, cate, t, 100 * rate, 100 * GIVE_UP))

    for f in csv.values():
        f.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("prepare")
    r = sub.add_parser("run")
    r.add_argument("--continue", dest="cont", action="store_true",
                   help="append to existing CSVs, skipping instances already in them")
    args = parser.parse_args()
    if args.cmd == "prepare":
        prepare()
    else:
        run(args.cont)
