# HPP-SIPP

https://github.com/user-attachments/assets/8799e82a-2dee-4678-a648-83ce7c17007a

Code for the paper *Heuristic Search for Hamiltonian Path Problem among Dynamic Obstacles*.
It contains the planner HPP-SIPP, the baselines MLA\* and LKH-OP, and the scripts to
generate instances and rerun the experiments.

## Layout

| Path | Content |
|---|---|
| `source/`, `include/` | grid planners: HPP-SIPP (`Algo.*`), MLA\* and LKH-OP (`include/baselines/`) |
| `include/hybrid_*.hpp` | HPP-SIPP and MLA\* on the lattice (unicycle model) |
| `LKH3/` | LKH, linked into the library to compute task sequences |
| `program/` | executables, see below |
| `python/` | instance generation, experiment scripts, plan animation (`viz.py`) |
| `data/` | maps `random-32` and `maze-32`; generated instances also go here |
| `PIE/` | submodule: lifelong MAPF solver that produces the moving obstacles |

Executables (in `build/`):

| Binary | Method |
|---|---|
| `api` | HPP-SIPP on the grid (`-w` heuristic weight; `-w 0` disables the heuristic; `--nolazy` turns off lazy evaluation) |
| `run_cmp` | MLA\* on a fixed LKH sequence (`-s tsp -w <weight>`) |
| `unsafe` | LKH-OP |
| `hybrid_plan` | lattice planners: `--joint` is HPP-SIPP, default is MLA\* |
| `hybrid_convert` | turns obstacle trajectories into safety constraints (used by `python/gen.py`) |

Run any binary with `--help` for its options.

## Setup

[pixi](https://pixi.sh) installs everything the build and the scripts need
(CMake, C/C++ compilers, Boost, Python packages, ffmpeg) into `.pixi/`; versions are
pinned in `pixi.lock`. Supported platforms: Linux x86-64, macOS (arm64, x86-64).

```bash
git clone --recursive <this-repo> && cd <this-repo>
pixi run build        # planners into build/
pixi run build-pie    # PIE/build/lifelong (only needed to generate grid instances)
```

Run all commands below from the repo root. The Python scripts start themselves in
the pixi environment (`#!/usr/bin/env -S pixi run python`); for anything else, prefix
it with `pixi run` or enter the environment once with `pixi shell`.

## Reproduce the experiments

Every planner run has a 120 s time limit.

### 1. Generate instances

```bash
./python/gen_lorr.py all     # data/{random,maze}-32{,x2,x4}/lorr-instances/
./python/expr_scale.py prepare   # data/{random,maze}-32-scale/lorr-instances/
./python/gen.py demo_batch   # data/hybrid_set/  (lattice experiment)
```

`gen_lorr.py all` runs PIE with 50–200 agents on each map, records their paths as
moving obstacles, and samples 100 instances per setting. Instance files are named
`<pattern>-<#obstacles>-<#targets>-<i>.json`; the pattern `random` is the *even*
pattern in the paper. PIE plans under a time limit, so the obstacle paths, and hence
the exact numbers, can differ from the paper on another machine.

### 2. Run

| Paper section | Command | Output |
|---|---|---|
| Impact of dynamic obstacles | `./simple_expr.sh` | `temp/{unsafe,mla,ours}.log` |
| Scalability of HPP-SIPP | `./python/expr_scale.py run` | `scale-lorr-output/ours.csv` |
| HPP-SIPP vs. MLA\*: varying targets, map size, moving obstacles; ablation | `./python/run_expr.py all` | `base-lorr-output/`, `varysize-lorr-output/`, `varydyn-lorr-output/`, `ablation-lorr-output-{lazy,nolazy}/` |
| Real robot experiment (grid vs. lattice runtime) | `./python/run_hybrid_expr.py --sr 0.25` | `hybrid_output/results-sr0.25.csv` |

`run_expr.py all` takes long; parts can be run alone:

```bash
./python/run_expr.py cmp -d random-32 -c cluster -t 16 -w 2   # one setting of the base experiment
./python/run_expr.py ablate                                    # lazy vs. no-lazy only
./python/expr_scale.py run --continue                          # resume an interrupted scalability run
```

In `*-lorr-output/`, each run writes `<method>/<map>/<instance>-....out`. Line 1 is the
header, line 2 the result row (cost, runtime, number of expanded states, ...), and the
rest is the plan. Figures, Table I and the statistical tests are computed from these
rows.

The flight in the real robot experiment uses the plan of `data/hybrid/generated/demo.json`
(`./python/gen.py demo`, then `build/hybrid_plan --joint --sr 0.25 <instance> <plan.json>`).

## Run a single instance

```bash
./build/api -m data/random-32/random-32-32-10.map \
            -i data/random-32/lorr-instances/cluster-100-16-0.json -o out.txt -w 1
```

Instance file:

```json
{
  "data": [{
    "source": 1293,
    "targetSet": [1907, 2108, 2234],
    "node_constraints": { "2108": [[0, 10], [20, 20]], "6": [[3, 3]] }
  }]
}
```

Vertex ids are `row * width + col`; `node_constraints` maps a vertex to the time
intervals `[l, r]` in which it is occupied.

The output file has a CSV header, one result row, and the plan as lines of
`row col time action`, where `action` is `WAIT`, `MOVE`, `SERVE` or `FINISH`.

## Animate a plan

`python/viz.py` renders a plan as an mp4. It draws the
map, the tasks (orange, green once served), the robot and its path, and the cells
that are unsafe at the current time (light red). A failed plan ends with a red cross.

Grid plan, i.e. the output file of `api`, `run_cmp` or `unsafe`:

```bash
./build/api -m data/random-32/random-32-32-10.map \
            -i data/random-32/lorr-instances/cluster-100-12-0.json -o out.txt
./python/viz.py grid -m data/random-32/random-32-32-10.map \
            -i data/random-32/lorr-instances/cluster-100-12-0.json -p out.txt -o grid.mp4
```

Hybrid (lattice) plan, i.e. the JSON written by `hybrid_plan` (run `./python/gen.py demo` first); moving obstacles are
drawn as red circles:

```bash
./build/hybrid_plan --joint --sr 0.25 data/hybrid/generated/demo.json plan.json
./python/viz.py hybrid plan.json -o hybrid.mp4
```

Useful options: `--speedup` (default 3; one grid timestep lasts one second),
`--detail` (draw the whole path, the rest of it dashed), `--no-cstrs` (hide unsafe
cells), `--env` (instance only, no plan; for a grid instance, `-p` can also be left out).
`./python/run_hybrid_expr.py --plans` keeps every plan of the lattice experiment,
grid and hybrid alike, as hybrid plan JSON that `viz.py hybrid` renders.
Run `./python/viz.py grid --help` for all options, and
`pixi run test-viz` for a self-check.

## License

MIT, see [LICENSE](LICENSE). Third-party code keeps its own license:
`LKH3/` (LKH by Keld Helsgaun) is distributed for research use only, see
`LKH3/README.txt`; `include/json/json.hpp` (nlohmann/json) and `include/CLI11.hpp`
(CLI11) carry their licenses in the file headers; `PIE/` is a submodule with its own
license.
