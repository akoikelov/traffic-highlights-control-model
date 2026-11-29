"""GIF коридора пр. Чуй: три способа управления одновременно, одни и те же машины.

Запуск из папки stage6 (после ноутбука 06_corridor.ipynb):
    uv run python make_gif.py            # час пик
    uv run python make_gif.py offpeak    # спокойное время
    uv run python make_gif.py peak east  # перекрёсток Курманжан Датка («бутылочное горлышко») вместо западной части
"""
import sys, json, re
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Polygon
from matplotlib.lines import Line2D
import xml.etree.ElementTree as ET
import sumolib, traci
import corridor as cr

SCEN = sys.argv[1] if len(sys.argv) > 1 else "peak"
PART = sys.argv[2] if len(sys.argv) > 2 else "west"
SCALE = {"peak": 1.0, "offpeak": 0.6}[SCEN]
START, SECONDS = 1500, 240            # смотрим 4 минуты после разогрева

cfg = json.load(open("output/corridor.json"))
P, (MAIN_E, MAIN_W) = cfg["calibration"], cfg["main_flows"]
net, corridor = cr.load_net()
sides = cr.side_streets(net, corridor)
stops_on_edge = {m.group(2): m.group(1) for m in
                 re.finditer(r'busStop id="([^"]+)" lane="([^"]+)_0"', (cr.WORK / "bus_stops.add.xml").read_text())}
demand = cr.write_demand(net, sides, MAIN_E * SCALE, MAIN_W * SCALE, P["q_side"] * SCALE, P["turn"], end=START + SECONDS + 10,
                         speed_factor=P["speed_factor"], out=cr.WORK / "gif_demand.rou.xml")
buses = cr.write_buses(net, stops_on_edge, dwell=P["dwell"], end=START + SECONDS + 10,
                       speed_factor=P["speed_factor"], out=cr.WORK / "gif_buses.rou.xml")
name2tls = dict(zip(corridor["перекрёсток"], corridor["tls"]))
opt_offsets = {name2tls[n]: v for n, v in cfg["best_offsets"]["Час пик"].items()}

RUNS = {"none": "Без координации (фиксированные 90 с)", "wave": "Волна от Optuna (фиксированные 90 с + сдвиги)",
        "mp": "Max-Pressure (каждый светофор по очередям)"}
conns, mps = {}, []
for key in RUNS:
    traci.start([str(cr.BIN / "sumo"), "-n", cr.NET, "-r", f"{demand},{buses}",
                 "-a", f"{cr.WORK / 'bus_stops.add.xml'},{cr.WORK / 'fixed.add.xml'}",
                 "--seed", "1", "--time-to-teleport", "300", "--no-step-log", "true", "--no-warnings", "true"], label=key)
    conns[key] = traci.getConnection(key)
cr.apply_offsets(conns["wave"], net, opt_offsets)
mps = [cr.MaxPressure(conns["mp"], t) for t in corridor["tls"]]

# Окно просмотра
xs_tls = corridor["x_м"].values
# west: плотная часть от Шопокова до Айтматова; east: «бутылочное горлышко» Курманжан Датка ±350 м
X0, X1 = (xs_tls[0] - 120, xs_tls[4] + 120) if PART == "west" else (xs_tls[5] - 350, xs_tls[5] + 350)
tls_y = {t: np.mean([c[0].getEdge().getToNode().getCoord()[1] for c in net.getTLS(t).getConnections()]) for t in corridor["tls"]}
in_view = [t for t, x in zip(corridor["tls"], xs_tls) if X0 < x < X1]
y_chuy = np.mean([tls_y[t] for t in in_view])
HALF = 70 if PART == "west" else 60
Y0, Y1 = y_chuy - HALF, y_chuy + HALF
links = {t: conns["none"].trafficlight.getControlledLinks(t) for t in corridor["tls"]}
sig_pts = [(t, i, *net.getLane(lk[0][0]).getShape()[-1]) for t in corridor["tls"] for i, lk in enumerate(links[t]) if lk]
sig_pts = [p for p in sig_pts if X0 < p[2] < X1 and Y0 < p[3] < Y1]

frames = {k: [] for k in RUNS}
while conns["none"].simulation.getTime() < START + SECONDS:
    for key, c in conns.items():
        c.simulationStep()
        now = c.simulation.getTime()
        if key == "mp":
            for mp in mps:
                mp.step(now)
        if now >= START:
            vehs = []
            for v in c.vehicle.getIDList():
                x, y = c.vehicle.getPosition(v)
                if X0 - 20 < x < X1 + 20 and Y0 - 20 < y < Y1 + 20:
                    vehs.append((x, y, c.vehicle.getSpeed(v), v.startswith("bus")))
            states = {t: c.trafficlight.getRedYellowGreenState(t) for t in corridor["tls"]}
            frames[key].append((now, vehs, states))
for c in conns.values():
    c.close()

# Рисуем
FW = 14; PT = FW * 72 / (X1 - X0)
panel_h = FW * (Y1 - Y0) / (X1 - X0)
FIG_H = 3 * panel_h + 0.5 * 3 + 1.1          # три панели + место под их заголовки + шапка
fig, axes = plt.subplots(3, 1, figsize=(FW, FIG_H))
bg = "#e8eee4"; fig.patch.set_facecolor(bg)
fig.subplots_adjust(0, 0.01, 1, 1 - 1.1 / FIG_H, hspace=0.5 / panel_h)
SIG = {"G": "#00c000", "g": "#90ee90", "y": "#ffd000", "r": "#e00000"}
art = {}
for ax, key in zip(axes, RUNS):
    ax.set_facecolor(bg)
    for e in net.getEdges():
        for lane in e.getLanes():
            xs, ys = zip(*lane.getShape())
            ax.plot(xs, ys, color="#7d7d7d", lw=lane.getWidth() * PT, solid_capstyle="butt", zorder=1)
    for n in net.getNodes():
        if len(n.getShape()) > 2:
            ax.add_patch(Polygon(n.getShape(), color="#7d7d7d", zorder=1))
    for _, r in corridor.iterrows():
        if X0 < r["x_м"] < X1:
            ax.text(r["x_м"], Y1 - 8, r["перекрёсток"], ha="center", va="top", fontsize=8, color="#333")
    sig = ax.scatter([p[2] for p in sig_pts], [p[3] for p in sig_pts], s=(2.2 * PT) ** 2, zorder=6, edgecolor="k", lw=0.4)
    cars = ax.scatter([], [], s=(3.4 * PT) ** 2, marker="s", zorder=3, edgecolor="k", linewidths=0.3)
    bus = ax.scatter([], [], s=(6.5 * PT) ** 2, marker="s", zorder=4, color="#ffd400", edgecolor="k", linewidths=1)
    title = ax.set_title("", fontsize=11, loc="left")
    ax.set_xlim(X0, X1); ax.set_ylim(Y0, Y1); ax.set_aspect("equal"); ax.axis("off")
    art[key] = (cars, bus, sig, title)
fig.legend(handles=[Line2D([], [], marker="s", ls="", ms=8, mfc="#ffd400", mec="k", label="автобус"),
                    Line2D([], [], marker="s", ls="", ms=6, mfc="#1f77b4", mec="k", label="машина едет"),
                    Line2D([], [], marker="s", ls="", ms=6, mfc="#d62728", mec="k", label="машина стоит"),
                    Line2D([], [], marker="o", ls="", ms=7, mfc="#00c000", mec="k", label="сигнал светофора")],
           loc="upper center", bbox_to_anchor=(0.5, 1 - 0.45 / FIG_H), ncol=4, fontsize=10, frameon=False)
sup = fig.suptitle("", fontsize=13, y=1 - 0.12 / FIG_H)
scen_name = {"peak": "Час пик", "offpeak": "Спокойное время"}[SCEN]

stopped_hist = {k: [] for k in RUNS}

def draw(i):
    if i == 0:
        for k in stopped_hist:
            stopped_hist[k].clear()
    out = []
    for key, (cars, bus, sig, title) in art.items():
        t, vehs, states = frames[key][i]
        c = [v for v in vehs if not v[3]]; b = [v for v in vehs if v[3]]
        cars.set_offsets([(v[0], v[1]) for v in c] or np.empty((0, 2)))
        cars.set_facecolor(["#d62728" if v[2] < 0.5 else "#1f77b4" for v in c])
        bus.set_offsets([(v[0], v[1]) for v in b] or np.empty((0, 2)))
        sig.set_facecolor([SIG.get(states[p[0]][p[1]], "#e00000") for p in sig_pts])
        stopped_hist[key].append(sum(1 for v in vehs if v[2] < 0.5 and X0 < v[0] < X1))
        title.set_text(f"  {RUNS[key]}   |   стоит сейчас: {stopped_hist[key][-1]},  в среднем: {np.mean(stopped_hist[key]):.0f}")
        out += [cars, bus, sig, title]
    m, s = divmod(int(frames["none"][i][0] - START), 60)
    sup.set_text(f"{scen_name}: коридор пр. Чуй ({'запад, Шопокова – Айтматова' if PART == 'west' else 'перекрёсток Курманжан Датка'})   {m}:{s:02d}")
    return out

out = Path("output") / f"corridor_{SCEN}_{PART}.gif"
n = min(len(f) for f in frames.values())
FuncAnimation(fig, draw, frames=range(0, n, 1)).save(out, writer=PillowWriter(fps=12), dpi=80)
print("Сохранено:", out, f"({out.stat().st_size / 1e6:.1f} МБ)")
