"""GIF «бок о бок»: фиксированный светофор 90 с против Max-Pressure в одном и том же сценарии.

Запуск из папки stage4:
    uv run python make_gif.py             # час пик
    uv run python make_gif.py peak120     # пик +20% машин
"""
import os, sys, json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Polygon
from matplotlib.lines import Line2D
import xml.etree.ElementTree as ET
import sumo, sumolib, traci
from maxpressure import MaxPressure, approach_edges, TLS_ID, NET

SCEN = sys.argv[1] if len(sys.argv) > 1 else "peak"
START, SECONDS, STEP = 1500, 180, 0.5
os.environ["SUMO_HOME"] = sumo.SUMO_HOME
BIN = Path(sumo.SUMO_HOME) / "bin"
S3 = Path("../stage3/sumo")
net = sumolib.net.readNet(NET, withPrograms=True)
cx, cy = np.mean([c[0].getEdge().getToNode().getCoord() for c in net.getTLS(TLS_ID).getConnections()], axis=0)

RUNS = {"fixed": ("Фиксированный 90 с", f"sumo/tl_fixed_90_{SCEN}.add.xml"),
        "mp": ("Max-Pressure", f"sumo/tl_fixed_90_{SCEN}.add.xml")}
conns = {}
for key, (_, tl) in RUNS.items():
    traci.start([str(BIN / "sumo"), "-n", NET, "-r", f"sumo/{SCEN}.rou.xml", "-a", f"{S3 / 'bus_stops.add.xml'},{tl}",
                 "--step-length", str(STEP), "--seed", "1", "--no-step-log", "true", "--no-warnings", "true"], label=key)
    conns[key] = traci.getConnection(key)
mp = MaxPressure(approach_edges(f"sumo/{SCEN}.rou.xml"), conn=conns["mp"])
links = conns["fixed"].trafficlight.getControlledLinks(TLS_ID)
frames = {k: [] for k in RUNS}
while conns["fixed"].simulation.getTime() < START + SECONDS:
    for key, c in conns.items():
        c.simulationStep()
        now = c.simulation.getTime()
        if key == "mp" and now == int(now):
            mp.step(now)
        if now >= START:
            vehs = [(*c.vehicle.getPosition(v), c.vehicle.getSpeed(v), v.startswith("bus")) for v in c.vehicle.getIDList()]
            frames[key].append((now, vehs, c.trafficlight.getRedYellowGreenState(TLS_ID)))
for c in conns.values():
    c.close()

X0, X1, Y0, Y1 = cx - 260, cx + 260, cy - 40, cy + 150
FW = 11; PT = FW * 72 / (X1 - X0)
fig, axes = plt.subplots(2, 1, figsize=(FW, 2 * FW * (Y1 - Y0) / (X1 - X0) + 1.2))
bg = "#e8eee4"; fig.patch.set_facecolor(bg)
fig.subplots_adjust(0, 0.02, 1, 0.86, hspace=0.18)
stops = list(ET.parse(S3 / "bus_stops.add.xml").getroot().iter("busStop"))
sig_pts = [(i, *net.getLane(lk[0][0]).getShape()[-1]) for i, lk in enumerate(links) if lk]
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
    for bs in stops:
        lane = net.getLane(bs.get("lane"))
        pts = [sumolib.geomhelper.positionAtShapeOffset(lane.getShape(), p)
               for p in np.linspace(float(bs.get("startPos")), float(bs.get("endPos")), 5)]
        xs, ys = zip(*pts)
        ax.plot(xs, ys, color="#f4c430", lw=lane.getWidth() * PT * 1.1, alpha=0.45, zorder=1.2, solid_capstyle="butt")
    sig = ax.scatter([p[1] for p in sig_pts], [p[2] for p in sig_pts], s=(2.4 * PT) ** 2, zorder=6, edgecolor="k", lw=0.6)
    cars = ax.scatter([], [], s=(3.6 * PT) ** 2, marker="s", zorder=3, edgecolor="k", linewidths=0.4)
    buses = ax.scatter([], [], s=(7 * PT) ** 2, marker="s", zorder=4, color="#ffd400", edgecolor="k", linewidths=1.2)
    title = ax.set_title("", fontsize=12, loc="left")
    ax.set_xlim(X0, X1); ax.set_ylim(Y0, Y1); ax.set_aspect("equal"); ax.axis("off")
    art[key] = (cars, buses, sig, title)
fig.legend(handles=[Line2D([], [], marker="s", ls="", ms=8, mfc="#ffd400", mec="k", label="автобус"),
                    Line2D([], [], marker="s", ls="", ms=6, mfc="#1f77b4", mec="k", label="машина едет"),
                    Line2D([], [], marker="s", ls="", ms=6, mfc="#d62728", mec="k", label="машина стоит"),
                    Line2D([], [], marker="o", ls="", ms=7, mfc="#00c000", mec="k", label="сигнал светофора")],
           loc="upper center", bbox_to_anchor=(0.5, 0.945), ncol=4, fontsize=10, frameon=False)
name = {"peak": "Час пик", "offpeak": "Спокойное время", "peak120": "Пик +20% машин"}.get(SCEN, SCEN)
sup = fig.suptitle("", fontsize=13, y=0.985)

def inside(x, y): return X0 < x < X1 and Y0 < y < Y1
def draw(i):
    out = []
    for key, (cars, buses, sig, title) in art.items():
        t, vehs, state = frames[key][i]
        c = [v for v in vehs if not v[3]]; b = [v for v in vehs if v[3]]
        cars.set_offsets([(v[0], v[1]) for v in c] or np.empty((0, 2)))
        cars.set_facecolor(["#d62728" if v[2] < 0.5 else "#1f77b4" for v in c])
        buses.set_offsets([(v[0], v[1]) for v in b] or np.empty((0, 2)))
        sig.set_facecolor([SIG.get(state[k], "#e00000") for k, _, _ in sig_pts])
        stopped = sum(1 for v in vehs if v[2] < 0.5 and inside(v[0], v[1]))
        title.set_text(f"  {RUNS[key][0]}   |   машин стоит: {stopped}")
        out += [cars, buses, sig, title]
    m, s = divmod(int(frames["fixed"][i][0] - START), 60)
    sup.set_text(f"{name}, пр. Чуй × ул. Лермонтова   {m}:{s:02d}")
    return out

out = Path("output") / f"compare_fixed90_vs_maxpressure_{SCEN}.gif"
FuncAnimation(fig, draw, frames=min(len(f) for f in frames.values())).save(out, writer=PillowWriter(fps=16), dpi=72)
print("Сохранено:", out, f"({out.stat().st_size / 1e6:.1f} МБ)")
