def ablation_conf():
    ablation = {
        "outdir": "./ablation-lorr-output",
        "scens": [
            {
                "datadir": "./data/random-32",
                "mapfile": "./data/random-32/random-32-32-10.map",
                "nobst": 100,
            },
            {
                "datadir": "./data/random-32x2",
                "mapfile": "./data/random-32x2/env.map",
                "nobst": 100,
            },
            {
                "datadir": "./data/random-32x4",
                "mapfile": "./data/random-32x4/env.map",
                "nobst": 100,
            },
            {
                "datadir": "./data/maze-32",
                "mapfile": "./data/maze-32/maze-32-32-4.map",
                "nobst": 100,
            },
            {
                "datadir": "./data/maze-32x2",
                "mapfile": "./data/maze-32x2/env.map",
                "nobst": 100,
            },
            {
                "datadir": "./data/maze-32x4",
                "mapfile": "./data/maze-32x4/env.map",
                "nobst": 100,
            },
        ],
    }
    return ablation


def conf(exprname: str, name: str):
    base = {
        "random-32": {
            "datadir": "./data/random-32",
            "mapfile": "./data/random-32/random-32-32-10.map",
            "outdir": "./base-lorr-output",
            "nobst": 100,
        },
        "maze-32": {
            "datadir": "./data/maze-32",
            "mapfile": "./data/maze-32/maze-32-32-4.map",
            "outdir": "./base-lorr-output",
            "nobst": 100,
        },
    }
    varysize = {
        # vary size
        "random-32": {
            "datadir": "./data/random-32",
            "mapfile": "./data/random-32/random-32-32-10.map",
            "outdir": "./varysize-lorr-output",
            "nobst": 100,
        },
        "random-32x2": {
            "datadir": "./data/random-32x2",
            "mapfile": "./data/random-32x2/env.map",
            "outdir": "./varysize-lorr-output",
            "nobst": 100,
        },
        "random-32x4": {
            "datadir": "./data/random-32x4",
            "mapfile": "./data/random-32x4/env.map",
            "outdir": "./varysize-lorr-output",
            "nobst": 100,
        },
        "maze-32": {
            "datadir": "./data/maze-32",
            "mapfile": "./data/maze-32/maze-32-32-4.map",
            "outdir": "./varysize-lorr-output",
            "nobst": 100,
        },
        "maze-32x2": {
            "datadir": "./data/maze-32x2",
            "mapfile": "./data/maze-32x2/env.map",
            "outdir": "./varysize-lorr-output",
            "nobst": 100,
        },
        "maze-32x4": {
            "datadir": "./data/maze-32x4",
            "mapfile": "./data/maze-32x4/env.map",
            "outdir": "./varysize-lorr-output",
            "nobst": 100,
        },
    }
    varydyn = {
        # vary dynobst
        "random-32x2-50": {
            "datadir": "./data/random-32x2",
            "mapfile": "./data/random-32x2/env.map",
            "outdir": "./varydyn-lorr-output",
            "nobst": 50,
        },
        "random-32x2-100": {
            "datadir": "./data/random-32x2",
            "mapfile": "./data/random-32x2/env.map",
            "outdir": "./varydyn-lorr-output",
            "nobst": 100,
        },
        "random-32x2-150": {
            "datadir": "./data/random-32x2",
            "mapfile": "./data/random-32x2/env.map",
            "outdir": "./varydyn-lorr-output",
            "nobst": 150,
        },
        "random-32x2-200": {
            "datadir": "./data/random-32x2",
            "mapfile": "./data/random-32x2/env.map",
            "outdir": "./varydyn-lorr-output",
            "nobst": 200,
        },
        "maze-32x2-50": {
            "datadir": "./data/maze-32x2",
            "mapfile": "./data/maze-32x2/env.map",
            "outdir": "./varydyn-lorr-output",
            "nobst": 50,
        },
        "maze-32x2-100": {
            "datadir": "./data/maze-32x2",
            "mapfile": "./data/maze-32x2/env.map",
            "outdir": "./varydyn-lorr-output",
            "nobst": 100,
        },
        "maze-32x2-150": {
            "datadir": "./data/maze-32x2",
            "mapfile": "./data/maze-32x2/env.map",
            "outdir": "./varydyn-lorr-output",
            "nobst": 150,
        },
        "maze-32x2-200": {
            "datadir": "./data/maze-32x2",
            "mapfile": "./data/maze-32x2/env.map",
            "outdir": "./varydyn-lorr-output",
            "nobst": 200,
        },
    }
    allexprs = {
        "base": base,
        "varysize": varysize,
        "varydyn": varydyn,
    }
    return allexprs[exprname][name]
