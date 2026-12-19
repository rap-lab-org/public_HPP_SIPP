#!/usr/bin/env -S pixi run python
from collections import defaultdict
from itertools import product
from typing import Tuple, Dict, TypeAlias
import json
import random
import argparse
from instance import Vert, GridMap, LoRRInstance
from pathlib import Path
import os

DIRECTION: Dict[str, int] = {"E": 0, "N": 1, "W": 2, "S": 3, "N/A": -1}

ST_STATE: TypeAlias = tuple[int, int, int]

CURDIR = Path(__file__).parent.resolve()


def to_interval(lst: list[int]) -> list[tuple[int, int]]:
    lst.sort()
    res = []
    pl = 0
    while pl < len(lst):
        vl = lst[pl]
        pr = pl
        while pr + 1 < len(lst) and lst[pr + 1] == lst[pr] + 1:
            pr += 1
        vr = lst[pr]
        res.append((vl, vr))
        pl = pr + 1
    return res


def state_transition(
    cur_state: Tuple[int, int, int], motion: str
) -> Tuple[int, int, int]:
    if motion == "F":  # Forward
        if cur_state[-1] == 0:  # Right
            return (cur_state[0], cur_state[1] + 1, cur_state[2])
        if cur_state[-1] == 1:  # Up
            return (cur_state[0] - 1, cur_state[1], cur_state[2])
        if cur_state[-1] == 2:  # Left
            return (cur_state[0], cur_state[1] - 1, cur_state[2])
        if cur_state[-1] == 3:  # Down
            return (cur_state[0] + 1, cur_state[1], cur_state[2])
    elif motion == "R":  # Clockwise
        return (cur_state[0], cur_state[1], (cur_state[2] + 3) % 4)
    elif motion == "C":  # Counter-clockwise
        return (cur_state[0], cur_state[1], (cur_state[2] + 1) % 4)
    elif motion in ["W", "T"]:
        return cur_state
    assert False
    return cur_state


def save_data(
    source: int,
    targets: list[int],
    node_cstrs: dict[int, list[tuple[int, int]]],
    data_path: str,
    mapfile: str,
):
    data = {
        "map": mapfile,
        "data": [
            {"source": source, "targetSet": targets, "node_constraints": node_cstrs}
        ],
    }
    with open(data_path, "w") as f:
        json.dump(data, f, indent=2)
    return data_path


def extract_path(planfile: str):
    data = json.load(open(planfile, "r"))
    teamsize: int = data["teamSize"]
    paths: dict[int, list[tuple[int, int, int]]] = {}

    for aid in range(teamsize):
        sy, sx, d = data["start"][aid]
        paths[aid] = [(sy, sx, DIRECTION[d])]

    for aid in range(teamsize):
        actions = data["actualPaths"][aid].split(",")
        for action in actions:
            nxt = state_transition(paths[aid][-1], action)
            paths[aid].append(nxt)
    res = {
        aid: [(x, y, i) for i, (y, x, _) in enumerate(path)]
        for aid, path in paths.items()
    }
    return res


def run_lorr(saveto: str, planlimit: int = 50, maxt: int = 500):
    import subprocess

    piedir = f"{CURDIR}/../PIE"
    exec = f"{piedir}/build/lifelong"
    infile = f"{piedir}/gen_problems/env.json"

    cmd = [
        exec,
        "--inputFile",
        infile,
        "-o",
        saveto,
        "--planTimeLimit",
        str(planlimit),
        "--simulationTime",
        str(maxt),
    ]

    print("Run lielong: ", " ".join(cmd))
    subprocess.run(cmd)


def gen_lorr_inst_rnd(
    g: GridMap,
    targets: list[Vert],
    planfile: str,
    numagents: int = 200,
    numtask: int = 10000,
    tw: int = 50,
):
    tasks: list[tuple[Vert, Vert]] = []
    for _ in range(numtask):
        u = random.choice(g.freecells())
        v = random.choice(g.freecells())
        tasks.append((u, v))

    pool = [v for v in g.freecells() if v not in targets]
    random.shuffle(pool)
    print("pool size:", len(pool), "k:", numagents)
    agents: list[Vert] = pool[:numagents]
    # no duplication
    assert len(set(agents)) == len(agents)

    domaindir = f"{CURDIR}/../PIE/gen_problems/"
    inst = LoRRInstance(g, agents, tasks)
    inst.save(domaindir)

    run_lorr(planfile, planlimit=tw)


def gen_vert_cluster(g: GridMap, v: Vert, r: int = 3):
    from queue import Queue

    res: list[Vert] = []
    dist: dict[Vert, int] = {}
    open: Queue[tuple[Vert, int]] = Queue()
    open.put((v, 0))
    dist[v] = 0

    frees = set(g.freecells())

    dx = [0, 0, 1, -1]
    dy = [1, -1, 0, 0]

    while not open.empty():
        c, d = open.get()
        res.append(c)

        if d > r:
            continue

        for i in range(4):
            nx = c.x + dx[i]
            ny = c.y + dy[i]
            nxt = Vert(nx, ny)
            if nxt not in frees:
                continue
            if dist.get(nxt, 100) > d + 1:
                dist[nxt] = d + 1
                open.put((nxt, d + 1))
    assert len(res) == len(set(res))
    return res


def gen_instances(
    grid: GridMap,
    all_targets: list[Vert],
    numinst: int,
    numagent: int,
    domaindir: str,
    mapfile: str,
    obstPath: dict[int, list[tuple[int, int, int]]],
    pattern_cat: str,
    numtarget: list[int],
):
    INFT = 1 << 30
    from itertools import product

    print("Gen node constraints from lifelong plan ...")
    node_constraints: dict[int, set[int]] = defaultdict(set)
    for path in obstPath.values():
        for i, (x, y, t) in enumerate(path):
            vid = grid.vert2vid(Vert(x, y))
            node_constraints[vid].add(t)
            if i + 1 < len(path):
                nx, ny, _ = path[i + 1]
                nxtid = grid.vert2vid(Vert(nx, ny))
                node_constraints[nxtid].add(t)
            else:
                node_constraints[vid].add(INFT)
    cstrs: dict[int, list[tuple[int, int]]] = {
        k: to_interval(list(v)) for k, v in node_constraints.items()
    }

    obstStart = set([Vert(path[0][0], path[0][1]) for path in obstPath.values()])
    source_cand = [
        v
        for v in grid.freecells()
        if v not in all_targets
        and v not in obstStart
        and 0 not in node_constraints.get(grid.vert2vid(v), {})
    ]
    random.shuffle(source_cand)

    for t, i in product(numtarget, range(numinst)):
        targets = random.sample(all_targets, k=t)
        source = source_cand[i]

        print("Gen instance t:", t, ", i:", i, ", source:", source, ", targets:", targets)

        sourceid = grid.vert2vid(source)
        targetids = [grid.vert2vid(v) for v in targets]
        os.makedirs(f"{domaindir}/lorr-instances", exist_ok=True)
        outpath = f"{domaindir}/lorr-instances/{pattern_cat}-{numagent}-{t}-{i}.json"
        save_data(sourceid, targetids, cstrs, outpath, mapfile)


def gen_cluster_crowd_lorr_inst(
    g: GridMap,
    all_targets: list[Vert],
    planfile: str,
    numagents: int = 200,
    numtask: int = 10000,
    tw: int = 50,
):
    target_cluster = {v: gen_vert_cluster(g, v, 2) for v in all_targets}
    tasks: list[tuple[Vert, Vert]] = []
    tids = list(target_cluster.keys())
    random.shuffle(tids)

    while len(tasks) < numtask:
        for tid in tids:
            N = len(target_cluster[tid]) * 2
            for _ in range(N):
                u = random.choice(target_cluster[tid])
                v = random.choice(target_cluster[tid])
                tasks.append((u, v))
    tasks = tasks[:numtask]

    pool = [v for v in g.freecells() if v not in all_targets]
    random.shuffle(pool)
    print("pool size:", len(pool), "k:", numagents)
    agents: list[Vert] = pool[:numagents]
    # no duplication
    assert len(set(agents)) == len(agents)

    domaindir = f"{CURDIR}/../PIE/gen_problems/"
    inst = LoRRInstance(g, agents, tasks)
    inst.save(domaindir)

    run_lorr(planfile, planlimit=tw)


def gen_sparse_targets(g: GridMap, k: int = 24):
    cells = set(g.freecells())
    res: list[Vert] = []
    while len(res) < k:
        t = random.choice(list(cells))
        res.append(t)
        cluster = gen_vert_cluster(g, t, 2)
        for v in cluster:
            if v in cells:
                cells.remove(v)
    return res


def scale_up_grid(mapfile: str, outdir: str, ratio: int):
    grid = GridMap.from_file(mapfile)
    domain = mapfile.strip().split("/")[-2]
    newdomain = domain + f"x{ratio}"
    newfile = "env.map"
    scaled = grid.scale_up(ratio)
    os.makedirs(f"{outdir}/{newdomain}", exist_ok=True)
    scaled.save(f"{outdir}/{newdomain}/{newfile}")
    return scaled, f"{outdir}/{newdomain}"


def gen(
    mapfile: str,
    ninst: int,
    numagent: int,
    domaindir: str,
    numtarget: list[int],
    seed: int = 0,
    tw: int = 50,
    taskpattern: str = "random",
    scaleup: int = 1,
):
    grid = GridMap.from_file(mapfile)
    os.makedirs(domaindir, exist_ok=True)
    random.seed(seed)

    # 4 spares over the largest target count, as the old k=24 gave for max 20
    all_targets = gen_sparse_targets(grid, k=max(numtarget) + 4)
    if scaleup > 1:
        grid, domaindir = scale_up_grid(mapfile, domaindir.split("/")[-2], scaleup)
        all_targets = [Vert(v.x * scaleup, v.y * scaleup) for v in all_targets]

    planfile = f"{domaindir}/{taskpattern}-{numagent}-lorr.json"
    if taskpattern == "random":
        gen_lorr_inst_rnd(
            grid, all_targets, planfile, numagents=numagent, numtask=numagent * 5, tw=tw
        )
    elif taskpattern == "cluster":
        gen_cluster_crowd_lorr_inst(
            grid, all_targets, planfile, numagents=numagent, numtask=numagent * 5, tw=tw
        )

    obstPath = extract_path(planfile)
    dynfile = f"{domaindir}/{taskpattern}-{numagent}-lorr-dynobst.json"
    with open(dynfile, "w") as f:
        json.dump(obstPath, f, indent=2)
    gen_instances(
        grid,
        all_targets,
        ninst,
        numagent,
        domaindir,
        mapfile,
        obstPath,
        taskpattern,
        numtarget,
    )


def gen_vary_cate():
    domains = [
        # random domain
        {
            "map": "./data/random-32/random-32-32-10.map",
            "inst": 100,
            "N": 100,
            "tw": 100,
            "cate": "cluster",
        },
        {
            "map": "./data/random-32/random-32-32-10.map",
            "inst": 100,
            "N": 100,
            "tw": 100,
            "cate": "random",
        },
        # maze domain
        {
            "map": "./data/maze-32/maze-32-32-4.map",
            "inst": 100,
            "N": 100,
            "tw": 100,
            "cate": "cluster",
        },
        {
            "map": "./data/maze-32/maze-32-32-4.map",
            "inst": 100,
            "N": 100,
            "tw": 100,
            "cate": "random",
        },
    ]

    for domain in domains:
        odir = os.path.dirname(domain["map"])
        gen(
            domain["map"],
            domain["inst"],
            domain["N"],
            odir,
            seed=0,
            tw=domain["tw"],
            taskpattern=domain["cate"],
            numtarget=[12, 16, 20],
        )


def gen_vary_size():
    domains = [
        {
            "map": "./data/random-32/random-32-32-10.map",
            "inst": 100,
            "N": 100,
            "tw": 100,
            "cate": "cluster",
        },
        {
            "map": "./data/maze-32/maze-32-32-4.map",
            "inst": 100,
            "N": 100,
            "tw": 100,
            "cate": "cluster",
        },
    ]

    for domain, scale in product(domains, [2, 4]):
        odir = os.path.dirname(domain["map"])
        gen(
            domain["map"],
            domain["inst"],
            domain["N"],
            odir,
            seed=0,
            tw=domain["tw"],
            taskpattern=domain["cate"],
            scaleup=scale,
            numtarget=[12, 16, 20],
        )


def gen_vary_ndynobst():
    domains = [
        {
            "map": "./data/random-32/random-32-32-10.map",
            "inst": 100,
            "tw": 100,
            "cate": "cluster",
        },
        {
            "map": "./data/maze-32/maze-32-32-4.map",
            "inst": 100,
            "tw": 100,
            "cate": "cluster",
        },
    ]
    for domain, N in product(domains, [50, 150, 200]):
        odir = os.path.dirname(domain["map"])
        gen(
            domain["map"],
            domain["inst"],
            N,
            odir,
            seed=0,
            tw=domain["tw"],
            taskpattern=domain["cate"],
            scaleup=2,
            numtarget=[12, 16, 20],
        )


def gen_all():
    gen_vary_cate()
    gen_vary_size()
    gen_vary_ndynobst()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest="method")

    parser.add_argument("-N", type=int, default=200, help="number of agent")
    parser.add_argument("-inst", type=int, default=10, help="number of inst")
    parser.add_argument("-seed", default=0, type=int, help="random seed")
    parser.add_argument("-m", default="", type=str, help="map file")
    parser.add_argument(
        "-tw", default=50, type=int, help="time window per planning iteration"
    )
    # parser.add_argument("-maxt", type=int, help="max number of time steps")
    parser.add_argument("-o", default="", type=str, help="output directory")
    parser.add_argument("--dir", default="", type=str, help="domain directory")
    parser.add_argument("--plot", action="store_true", help="plot instance")
    parser.add_argument("-c", default="random", type=str, help="task pattern")
    parser.add_argument(
        "-t", nargs="+", type=int, default=[12, 16, 20], help="target counts"
    )

    genall = sub.add_parser("all")

    args = parser.parse_args()

    if args.method == "all":
        gen_all()
    else:
        if args.o == "":
            assert args.dir != ""
            args.o = f"{args.dir}"
        if args.m == "":
            assert args.dir != ""
            mapfiles = [file for file in os.listdir(args.dir) if file.endswith(".map")]
            assert len(mapfiles) == 1
            args.m = f"{args.dir}/{mapfiles[0]}"
        gen(
            args.m,
            args.inst,
            args.N,
            args.o,
            seed=args.seed,
            tw=args.tw,
            taskpattern=args.c,
            numtarget=args.t,
        )
