#!/usr/bin/env -S pixi run python
import argparse
from itertools import product
import subprocess
from pathlib import Path
from expr_conf import conf as full_conf
from expr_conf import ablation_conf
import pandas as pd
import os

CURDIR = Path(__file__).parent.resolve()


def run_inst(outfile: str, cmd: list[str]):
    print(f">> {' '.join(cmd)}")
    subprocess.run(cmd)
    res = Path(outfile)
    hasSol = False
    if res.exists():
        hasSol = True
    return hasSol


def run_ours(
    mapfile: str,
    instfile: str,
    outdir: str,
    heur: str,
    heurw: float,
    lazy: bool = True,
):
    instname = instfile.split("/")[-1].removesuffix(".json")
    domain = mapfile.split("/")[-2]
    resdir = f"{outdir}/ours/{domain}"
    os.makedirs(resdir, exist_ok=True)
    outfile = f"{resdir}/{instname}-{heur}-{heurw}.out"

    exe = f"{CURDIR}/../build/api"
    cmd = [exe, "-m", mapfile, "-i", instfile, "-o", outfile, "-H", heur, "-w", heurw]
    if not lazy:
        cmd.extend(["--nolazy"])
    ok = run_inst(outfile, [str(i) for i in cmd])
    if ok:
        with open(outfile, "r") as f:
            res = f.readlines()[1].strip()
        return ok, res
    return ok, ""


def run_mla(mapfile: str, instfile: str, outdir: str, seq: str, hw: int):
    instname = instfile.split("/")[-1].removesuffix(".json")
    domain = mapfile.split("/")[-2]
    resdir = f"{outdir}/mla/{domain}"
    os.makedirs(resdir, exist_ok=True)
    outfile = f"{resdir}/{instname}-{seq}-{hw}.out"

    exe = f"{CURDIR}/../build/run_cmp"
    cmd = [exe, "-m", mapfile, "-i", instfile, "-o", outfile, "-s", seq, "-w", hw]
    ok = run_inst(outfile, [str(i) for i in cmd])
    if ok:
        with open(outfile, "r") as f:
            res = f.readlines()[1].strip()
        return ok, res
    return ok, ""


def report_summary(ours_res: str, mla_res: str):
    ours = pd.read_csv(ours_res)
    mla = pd.read_csv(mla_res)
    TLE = 120.0
    ours["succ"] = ours.apply(lambda row: row["cost"] > 0 and row["rt_tot"] < TLE, axis=1)
    mla["succ"] = mla.apply(lambda row: row["cost"] > 0, axis=1)

    ours = ours[ours["succ"]]
    mla = mla[mla["succ"]]

    t = ours.merge(mla, on=["map", "inst"], suffixes=("_ours", "_mla"))
    t["cost_cmp"] = t["cost_mla"] / t["cost_ours"]
    t["rt_cmp"] = t["runtime"] / t["rt_tot"]

    print("[ours] suc rate: ", ours["succ"].sum())
    print("[mla] suc rate: ", mla["succ"].sum())
    print(
        f"[cost avg.] ours: {t['cost_ours'].mean():.2f}, mla: {t['cost_mla'].mean():.2f}"
    )
    print(
        f"[cost cmp: mla v.s. ours]\n"
        f"\tmin: {t['cost_cmp'].quantile(0):.2f}\n"
        f"\t25%: {t['cost_cmp'].quantile(0.25):.2f}\n"
        f"\t50%: {t['cost_cmp'].quantile(0.50):.2f}\n"
        f"\t75%: {t['cost_cmp'].quantile(0.75):.2f}\n"
        f"\tmax: {t['cost_cmp'].quantile(1.0):.2f}"
    )
    print(
        f"[runtiem cmp: mla v.s. ours]\n"
        f"\tmin: {t['rt_cmp'].quantile(0):.2f}\n"
        f"\t25%: {t['rt_cmp'].quantile(0.25):.2f}\n"
        f"\t50%: {t['rt_cmp'].quantile(0.50):.2f}\n"
        f"\t75%: {t['rt_cmp'].quantile(0.75):.2f}\n"
        f"\tmax: {t['rt_cmp'].quantile(1.0):.2f}"
    )


def run_all():
    # baseline
    for t, w in product([12, 16, 20], [1.0, 2.0]):
        run_cmp("base", "random-32", "MST", numt=t, w=w, cate="random")
        run_cmp("base", "random-32", "MST", numt=t, w=w, cate="cluster")
        run_cmp("base", "maze-32", "MST", numt=t, w=w, cate="random")
        run_cmp("base", "maze-32", "MST", numt=t, w=w, cate="cluster")

    for w in [1.0, 2.0]:
        t = 16
        # vary size
        run_cmp("varysize", "random-32", "MST", numt=t, w=w, cate="cluster")
        run_cmp("varysize", "random-32x2", "MST", numt=t, w=w, cate="cluster")
        run_cmp("varysize", "random-32x4", "MST", numt=t, w=w, cate="cluster")
        run_cmp("varysize", "maze-32", "MST", numt=t, w=w, cate="cluster")
        run_cmp("varysize", "maze-32x2", "MST", numt=t, w=w, cate="cluster")
        run_cmp("varysize", "maze-32x4", "MST", numt=t, w=w, cate="cluster")

        # vary dynobst
        for dom, ndyn in product(["random", "maze"], [50, 100, 150]):
            run_cmp("varydyn", f"{dom}-32x2-{ndyn}", "MST", numt=t, w=w, cate="cluster")
    run_ablation()


def run_ablation():
    data = ablation_conf()
    outdir = data["outdir"]
    header_ours = "map,inst,n_gen,n_expd,rt_init,rt_search,rt_tot,cost,n_pruned,n_heur"
    ninst = 100

    def report_res():
        df1 = pd.read_csv(f"{outdir}-lazy/res.csv")
        df2 = pd.read_csv(f"{outdir}-nolazy/res.csv")
        df1["succ"] = df1.apply(
            lambda row: row["cost"] > 0 and row["rt_tot"] < 120, axis=1
        )
        df2["succ"] = df2.apply(
            lambda row: row["cost"] > 0 and row["rt_tot"] < 120, axis=1
        )
        df1 = df1[df1["succ"]]
        df2 = df2[df2["succ"]]

        t = df1.merge(df2, on=["map", "inst"], suffixes=("_lazy", "_nolazy"))
        t["cost_cmp"] = t["cost_nolazy"] / t["cost_lazy"]
        t["rt_cmp"] = t["rt_tot_nolazy"] / t["rt_tot_lazy"]
        print("[Lazy] suc rate: ", df1["succ"].sum())
        print("[NoLazy] suc rate: ", df2["succ"].sum())
        print(
            f"[Cost Avg.] Lazy: {t['cost_lazy'].mean():.2f}, NoLazy: {t['cost_nolazy'].mean():.2f}"
        )
        print(
            f"[Cost cmp: NoLazy v.s. Lazy]\n"
            f"\tmin: {t['cost_cmp'].quantile(0):.2f}\n"
            f"\t25%: {t['cost_cmp'].quantile(0.25):.2f}\n"
            f"\t50%: {t['cost_cmp'].quantile(0.50):.2f}\n"
            f"\t75%: {t['cost_cmp'].quantile(0.75):.2f}\n"
            f"\tmax: {t['cost_cmp'].quantile(1.0):.2f}"
        )
        print(
            f"[Runtime cmp: NoLazy v.s. Lazy]\n"
            f"\tmin: {t['rt_cmp'].quantile(0):.2f}\n"
            f"\t25%: {t['rt_cmp'].quantile(0.25):.2f}\n"
            f"\t50%: {t['rt_cmp'].quantile(0.50):.2f}\n"
            f"\t75%: {t['rt_cmp'].quantile(0.75):.2f}\n"
            f"\tmax: {t['rt_cmp'].quantile(1.0):.2f}"
        )

    os.makedirs(f"{outdir}-lazy/", exist_ok=True)
    os.makedirs(f"{outdir}-nolazy/", exist_ok=True)
    for entry in data["scens"]:
        datadir = entry["datadir"]
        mapfile = entry["mapfile"]
        nobst = entry["nobst"]
        for w in [1.0, 2.0]:
            csvlazy = open(f"{outdir}-lazy/res.csv", "w")
            csvnolazy = open(f"{outdir}-nolazy/res.csv", "w")
            csvlazy.write(f"{header_ours}\n")
            csvnolazy.write(f"{header_ours}\n")
            for i in range(ninst):
                instfile = f"{datadir}/lorr-instances/cluster-{nobst}-16-{i}.json"
                ok, res = run_ours(
                    mapfile, instfile, outdir + "-lazy", "MST", w, lazy=True
                )
                if ok:
                    csvlazy.write(f"{res}\n")

                ok, res = run_ours(
                    mapfile, instfile, outdir + "-nolazy", "MST", w, lazy=False
                )
                if ok:
                    csvnolazy.write(f"{res}\n")
            csvlazy.close()
            csvnolazy.close()
            report_res()


def run_cmp(
    exprname: str,
    domain: str,
    H: str,
    numt: int = 10,
    w: float = 1.0,
    lazy: bool = True,
    cate: str = "cluster",
):
    ninst = 100
    dat = full_conf(exprname, domain)
    datadir = dat["datadir"]
    mapfile = dat["mapfile"]
    outdir = dat["outdir"]
    nobst = dat["nobst"]

    os.makedirs(outdir, exist_ok=True)

    header_ours = "map,inst,n_gen,n_expd,rt_init,rt_search,rt_tot,cost,n_pruned,n_heur"
    header_mla = "map,inst,expd,gen,cost,runtime,dijtime,tsptime,searchtime,status"
    csv_ours = open(f"{outdir}/ours.csv", "w")
    csv_mla = open(f"{outdir}/mla.csv", "w")

    csv_ours.write(f"{header_ours}\n")
    csv_mla.write(f"{header_mla}\n")

    for i in range(ninst):
        instfile = f"{datadir}/lorr-instances/{cate}-{nobst}-{numt}-{i}.json"
        ok0, res0 = run_ours(mapfile, instfile, outdir, H, w, lazy=lazy)
        ok1, res1 = run_mla(mapfile, instfile, outdir, "tsp", int(w))
        if ok0:
            csv_ours.write(f"{res0}\n")
        if ok1:
            csv_mla.write(f"{res1}\n")

    csv_ours.close()
    csv_mla.close()
    report_summary(f"{outdir}/ours.csv", f"{outdir}/mla.csv")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest="method")

    domains = ["random-32", "maze-32"]
    heurs = ["DP", "MST"]

    ours = sub.add_parser("ours")
    ours.add_argument("-i", type=str, help="instance file", required=True)
    ours.add_argument("-m", type=str, help="map file", required=True)
    ours.add_argument("-o", type=str, default="output", help="output dir", required=True)
    ours.add_argument("-w", type=float, default=1.0, help="subopt bound")
    ours.add_argument("-H", type=str, default="MST", help="heuristic method")
    ours.add_argument("--nolazy", action="store_true", help="without lazy heuristic")

    mla = sub.add_parser("mla")
    mla.add_argument("-i", type=str, help="instance file", required=True)
    mla.add_argument("-m", type=str, help="map file", required=True)
    mla.add_argument("-o", type=str, default="output", help="output dir", required=True)
    mla.add_argument("-s", type=str, default="tsp", help="ordering")

    cmp = sub.add_parser("cmp")
    cmp.add_argument(
        "-c",
        type=str,
        choices=["random", "cluster"],
        help="target distribution pattern",
        default="cluster",
    )
    cmp.add_argument("-t", type=int, help="number of targets", default=10)
    cmp.add_argument("-w", type=float, default=1.0, help="subopt bound")
    cmp.add_argument("-d", type=str, help="domain name", choices=domains, required=True)
    cmp.add_argument(
        "-H", type=str, default="MST", choices=heurs, help="heuristic method"
    )
    cmp.add_argument("--nolazy", action="store_true", help="without lazy heuristic")

    all = sub.add_parser("all")

    ablate = sub.add_parser("ablate")

    args = parser.parse_args()

    if args.method == "ours":
        run_ours(args.m, args.i, args.o, args.H, args.w, not args.nolazy)
    elif args.method == "mla":
        run_mla(args.m, args.i, args.o, args.s, int(args.w))
    elif args.method == "cmp":
        run_cmp("base", args.d, args.H, args.t, args.w, lazy=not args.nolazy, cate=args.c)
    elif args.method == "all":
        run_all()
    elif args.method == "ablate":
        run_ablation()
