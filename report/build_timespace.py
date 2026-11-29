"""Траектории машин на Чуй для интерактивной диаграммы «время—путь» (этап 6).
Запуск из папки stage6: uv run python ../report/build_timespace.py"""
import sys, json, re
from pathlib import Path
import numpy as np
sys.path.insert(0, ".")
import corridor as cr

cfg = json.load(open("output/corridor.json")); P = cfg["calibration"]; ME, MW = cfg["main_flows"]
net, corridor = cr.load_net(); sides = cr.side_streets(net, corridor)
soe = {m.group(2): m.group(1) for m in re.finditer(r'busStop id="([^"]+)" lane="([^"]+)_0"', (cr.WORK / "bus_stops.add.xml").read_text())}
W0, W1 = 1500, 1800
out = {"junctions": [{"name": n, "x": round(x)} for n, x in zip(corridor["перекрёсток"], corridor["x_м"])], "runs": {}}
name2tls = dict(zip(corridor["перекрёсток"], corridor["tls"]))
cases = {"none": None, "textbook": cr.green_wave_offsets(corridor, "E", 55),
         "optuna": {name2tls[n]: v for n, v in cfg["best_offsets"]["Час пик"].items()}}
for scale_name, scale in (("light", 0.3), ("peak", 1.0)):
    dem = cr.write_demand(net, sides, ME * scale, MW * scale, P["q_side"] * scale, P["turn"], end=W1 + 10,
                          speed_factor=P["speed_factor"], out=cr.WORK / "ts_demand.rou.xml")
    bus = cr.write_buses(net, soe, dwell=P["dwell"], end=W1 + 10, speed_factor=P["speed_factor"], out=cr.WORK / "ts_buses.rou.xml")
    for key, off in cases.items():
        _, _, traj = cr.run(net, corridor, dem, bus, cr.WORK / "bus_stops.add.xml", cr.WORK / "fixed.add.xml",
                            offsets=off, end=W1 + 5, record_trajectories=(W0, W1), label=f"ts{key}")
        east = traj[(traj["angle"] > 45) & (traj["angle"] < 135)]
        east = east[east["t"] % 2 == 0]                          # точка раз в 2 с — достаточно для линий
        veh = []
        for vid, g in east.groupby("id"):
            if len(g) < 3:
                continue
            veh.append({"bus": vid.startswith("bus"), "t": (g["t"] - W0).astype(int).tolist(), "x": g["x"].round().astype(int).tolist()})
        sig = traj.attrs["signals"]
        signals = {}
        for tid, g in sig.groupby("tls"):
            g = g.sort_values("t"); v = g["зелёный_на_восток"].values; t = (g["t"].values - W0).astype(int)
            changes = [[int(t[0]), bool(v[0])]] + [[int(t[i]), bool(v[i])] for i in range(1, len(v)) if v[i] != v[i - 1]]
            signals[corridor.set_index("tls").loc[tid, "перекрёсток"]] = changes
        out["runs"][f"{scale_name}_{key}"] = {"vehicles": veh, "signals": signals}
        print(scale_name, key, len(veh), flush=True)
Path("../report/timespace.json").write_text(json.dumps(out, ensure_ascii=False, separators=(",", ":")))
print(round(Path("../report/timespace.json").stat().st_size / 1024), "КБ")
