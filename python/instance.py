from typing import Optional
import json


class Vert:
    x: int
    y: int

    def __init__(self, x: int, y: int):
        self.x = x
        self.y = y

    def __eq__(self, rhs):
        return self.x == rhs.x and self.y == rhs.y

    def __hash__(self):
        return hash((self.x, self.y))

    def __str__(self):
        return f"({self.x}, {self.y})"


class GridMap:
    height: int
    width: int
    data: list[int]

    OBSTCHARS = list("STW@O#")

    def __init__(self, h: int, w: int):
        self.height = h
        self.width = w
        self.data = [0] * h * w

    @classmethod
    def from_file(cls, mapfile: str):
        g = GridMap(0, 0)
        with open(mapfile, "r") as f:
            raws = f.readlines()[1:]
            g.height = int(raws[0].split(" ")[-1])
            g.width = int(raws[1].split(" ")[-1])
            g.data = []
            raws = raws[3:]
            for i in range(g.height * g.width):
                r = g.v2r(i)
                c = g.v2c(i)
                var = 1 if raws[r][c] in cls.OBSTCHARS else 0
                g.data.append(var)
        return g

    @classmethod
    def from_strs(cls, rows: list[str]):
        height = len(rows)
        width = len(rows[0])
        g = GridMap(height, width)
        for r, row in enumerate(rows):
            for c, char in enumerate(row):
                if char in cls.OBSTCHARS:
                    g.set_obstacle(Vert(c, r))
        return g

    def v2r(self, vid: int):
        return vid // self.width

    def v2c(self, vid: int):
        return vid % self.width

    def vid2vert(self, vid: int) -> Vert:
        x = self.v2c(vid)
        y = self.v2r(vid)
        return Vert(x, y)

    def vert2vid(self, v: Vert):
        return v.y * self.width + v.x

    def set_obstacle(self, v: Vert):
        vid = self.vert2vid(v)
        assert vid < len(self.data)
        self.data[vid] = 1

    def obstacles(self) -> list[Vert]:
        res = []
        for i, v in enumerate(self.data):
            if v == 1:
                res.append(Vert(self.v2c(i), self.v2r(i)))
        return res

    def freecells(self) -> list[Vert]:
        res = []
        for i, v in enumerate(self.data):
            if v == 0:
                res.append(Vert(self.v2c(i), self.v2r(i)))
        return res

    def save(self, ofile: str):
        with open(ofile, "w") as f:
            f.write("type octile\n")
            f.write(f"height {self.height}\n")
            f.write(f"width {self.width}\n")
            f.write("map\n")
            for r in range(self.height):
                for c in range(self.width):
                    vid = self.vert2vid(Vert(c, r))
                    if self.data[vid] == 0:
                        f.write(".")
                    else:
                        f.write("@")
                f.write("\n")

    def scale_up(self, ratio: int):
        scaled = GridMap(self.height * ratio, self.width * ratio)
        obsts = set(self.obstacles())
        for r in range(scaled.height):
            for c in range(scaled.width):
                v = Vert(c, r)
                v0 = Vert(c//ratio, r//ratio)
                if v0 in obsts:
                    scaled.set_obstacle(v)
        return scaled


class LoRRInstance:
    g: GridMap
    agents: list[Vert]
    tasks: list[tuple[Vert, Vert]]

    def __init__(self, g: GridMap, agents: list[Vert], tasks: list[tuple[Vert, Vert]]):
        self.g = g
        self.agents = agents
        self.tasks = tasks

    def save(self, datadir: str):
        import os

        mapdir = f"{datadir}/maps"
        agentdir = f"{datadir}/agents"
        taskdir = f"{datadir}/tasks"
        version = "2024 LoRR"

        os.makedirs(datadir, exist_ok=True)
        os.makedirs(mapdir, exist_ok=True)
        os.makedirs(agentdir, exist_ok=True)
        os.makedirs(taskdir, exist_ok=True)

        info = {
            "mapFile": "maps/env.map",
            "agentFile": "agents/env.agents",
            "teamSize": len(self.agents),
            "taskFile": "tasks/env.tasks",
            "numTaskReveal": 1,
            "version": version,
        }

        self.g.save(f"{datadir}/{info['mapFile']}")

        with open(f"{datadir}/{info['agentFile']}", "w") as f:
            f.write(f"{len(self.agents)}\n")
            for v in self.agents:
                f.write(f"{self.g.vert2vid(v)}\n")

        with open(f"{datadir}/{info['taskFile']}", "w") as f:
            f.write(f"{len(self.tasks)}\n")
            for u, v in self.tasks:
                uid = self.g.vert2vid(u)
                vid = self.g.vert2vid(v)
                f.write(f"{uid} {vid}\n")

        json.dump(info, open(f"{datadir}/env.json", "w"), indent=2)


class Instance:
    g: GridMap
    mapfile: str
    starts: dict[int, Vert]
    goals: dict[int, Vert]
    init_mobs: list[Vert]
    paths: dict[int, list[Vert]]
    mobs: list[list[Vert]]

    def __init__(
        self,
        _g: GridMap,
        starts: Optional[dict[int, Vert]] = None,
        goals: Optional[dict[int, Vert]] = None,
        init_mobs: Optional[list[Vert]] = None,
        paths: Optional[dict[int, list[Vert]]] = None,
        mobs: Optional[list[list[Vert]]] = None,
    ):
        self.g = _g
        self.starts = starts if starts is not None else {}
        self.goals = goals if goals is not None else {}
        self.paths = paths if paths is not None else {}
        self.init_mobs = init_mobs if init_mobs is not None else []
        self.mobs = mobs if mobs is not None else []

    def load_inst(self, instfile: str):
        self.starts = {}
        self.goals = {}
        self.init_mobs = []
        dat = json.load(open(instfile, "r"))
        for agent in dat["agents"]:
            sx, sy = agent["start"]
            self.starts[agent["id"]] = Vert(sx, sy)
            gx, gy = agent["goal"]
            self.goals[agent["id"]] = Vert(gx, gy)
        for obst in dat["mobsts"]:
            vx, vy = obst
            self.init_mobs.append(Vert(vx, vy))
        return self.starts, self.goals

    def load_path(self, pathfile: str):
        dat = json.load(open(pathfile, "r"))
        self.paths = {}
        paths = dat["paths"]
        for aid, path in paths.items():
            self.paths[int(aid)] = []
            for v in path:
                x, y = v
                self.paths[int(aid)].append(Vert(x, y))
        return self.paths

    def load_mobsts(self, pathfile: str):
        dat = json.load(open(pathfile, "r"))
        self.mobs = []
        mobsts = dat.get("mobsts", [])
        for cur_mobsts in mobsts:
            vs: list[Vert] = []
            for v in cur_mobsts:
                x, y = v
                vs.append(Vert(x, y))
            self.mobs.append(vs)
        return self.mobs

    def to_dict(self):
        agents = []
        for i in self.starts.keys():
            sx, sy = self.starts[i].x, self.starts[i].y
            gx, gy = self.goals[i].x, self.goals[i].y
            agents.append(dict(id=i, start=[sx, sy], goal=[gx, gy]))
        mobs = []
        for obs in self.init_mobs:
            mobs.append((obs.x, obs.y))
        dat = dict(mapfile=self.mapfile, agents=agents, mobsts=mobs)
        return dat

    def save(self, ofile: str):
        json.dump(self.to_dict(), open(ofile, "w"), indent=2)

    def figsize(self, base=12):
        r = self.g.height / self.g.width
        return (base, base * r)
