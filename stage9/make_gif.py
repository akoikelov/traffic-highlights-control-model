"""GIF сети «Чуй + Киевская» С ПЕШЕХОДАМИ: три способа управления одновременно, одни и те же машины и люди.

Запуск из папки stage9 (после ноутбука 09b_network_pedestrians.ipynb):
    uv run python make_gif.py
"""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Polygon
from matplotlib.lines import Line2D
import sumolib, traci
import network_peds as npd
nw = npd.nw

START, SECONDS = 1500, 180
W = npd.WORK
nw.NET = npd.NET_PED
net, tls = nw.load_net()
cross = npd.crossings()
net_full = sumolib.net.readNet(npd.NET_PED, withInternal=True)
for f in ("demand_ped.rou.xml", "buses_ped.rou.xml", "peds_net_150.rou.xml", "fixed_ped.add.xml", "actuated_ped.add.xml"):
    assert (W / f).exists(), f"нет {f}: сначала запустите ноутбук 09b_network_pedestrians.ipynb"

RUNS = {"fixed": ("Обычные светофоры (90 с)", "fixed_ped.add.xml", False),
        "act": ("Actuated (по датчикам)", "actuated_ped.add.xml", False),
        "mp": ("Max-Pressure (по очередям)", "fixed_ped.add.xml", True)}
conns, mps = {}, {}
for key, (_, prog, use_mp) in RUNS.items():
    traci.start([str(nw.BIN / "sumo"), "-n", npd.NET_PED,
                 "-r", f"{W / 'demand_ped.rou.xml'},{W / 'buses_ped.rou.xml'},{W / 'peds_net_150.rou.xml'}",
                 "-a", f"{W / 'bus_stops_ped.add.xml'},{W / prog}", "--seed", "1", "--time-to-teleport", "300",
                 "--device.rerouting.probability", "0.3", "--device.rerouting.period", "60",
                 "--ignore-route-errors", "true", "--no-step-log", "true", "--no-warnings", "true"], label=f"g{key}")
    conns[key] = traci.getConnection(f"g{key}")
    if use_mp:
        mps[key] = [npd.cp.MaxPressure(conns[key], t, cross) for t in tls["tls"]]

X0, X1 = 1000, 2150                                   # центр участка: от Логвиненко до Абдрахманова
Y0, Y1 = 130, 420
frames = {k: [] for k in RUNS}
while conns["fixed"].simulation.getTime() < START + SECONDS:
    for key, c in conns.items():
        c.simulationStep()
        now = c.simulation.getTime()
        for mp in mps.get(key, []):
            mp.step(now)
        if now >= START:
            vehs = [(*c.vehicle.getPosition(v), c.vehicle.getSpeed(v), v.startswith("bus")) for v in c.vehicle.getIDList()]
            vehs = [v for v in vehs if X0 - 20 < v[0] < X1 + 20 and Y0 - 20 < v[1] < Y1 + 20]
            peds = [(*c.person.getPosition(p), c.person.getSpeed(p)) for p in c.person.getIDList()]
            peds = [p for p in peds if X0 < p[0] < X1 and Y0 < p[1] < Y1]
            states = {t: c.trafficlight.getRedYellowGreenState(t) for t in tls["tls"]}
            frames[key].append((now, vehs, peds, states))
for c in conns.values():
    c.close()

sig_pts = []
for t in tls["tls"]:
    for a, b, i in net.getTLS(t).getConnections():
        if a.getID().startswith(":"):
            continue
        x, y = a.getShape()[-1]
        if X0 < x < X1 and Y0 < y < Y1:
            sig_pts.append((t, i, x, y))

FW = 13; PT = FW * 72 / (X1 - X0); panel_h = FW * (Y1 - Y0) / (X1 - X0)
FIG_H = 3 * panel_h + 1.5 + 1.1
fig, axes = plt.subplots(3, 1, figsize=(FW, FIG_H))
bg = "#e8eee4"; fig.patch.set_facecolor(bg)
fig.subplots_adjust(0, 0.01, 1, 1 - 1.1 / FIG_H, hspace=0.5 / panel_h)
SIG = {"G": "#00c000", "g": "#90ee90", "y": "#ffd000", "r": "#e00000"}
art = {}
for ax, key in zip(axes, RUNS):
    ax.set_facecolor(bg)
    for e in net_full.getEdges(withInternal=True):
        for lane in e.getLanes():
            xs, ys = zip(*lane.getShape())
            if max(xs) < X0 - 60 or min(xs) > X1 + 60:
                continue
            if e.getFunction() == "crossing":
                ax.plot(xs, ys, color="white", lw=lane.getWidth() * PT, solid_capstyle="butt", zorder=2)
            elif e.getFunction() == "walkingarea":
                if len(lane.getShape()) > 2:
                    ax.add_patch(Polygon(lane.getShape(), color="#cdb991", zorder=1.5))
            elif lane.allows("pedestrian") and not lane.allows("passenger"):
                ax.plot(xs, ys, color="#cdb991", lw=lane.getWidth() * PT, solid_capstyle="butt", zorder=1.5)
            elif e.getID().startswith("bus_"):
                ax.plot(xs, ys, color="#c9a227", lw=lane.getWidth() * PT, solid_capstyle="butt", zorder=1.2)
            elif not e.getID().startswith(":"):
                ax.plot(xs, ys, color="#7d7d7d", lw=lane.getWidth() * PT, solid_capstyle="butt", zorder=1)
    for n in net.getNodes():
        if len(n.getShape()) > 2 and X0 - 60 < n.getCoord()[0] < X1 + 60:
            ax.add_patch(Polygon(n.getShape(), color="#7d7d7d", zorder=1))
    ax.text(X0 + 8, 395, "пр. Чуй", fontsize=10, color="#234", weight="bold")
    ax.text(X0 + 8, 150, "ул. Киевская", fontsize=10, color="#234", weight="bold")
    sig = ax.scatter([p[2] for p in sig_pts], [p[3] for p in sig_pts], s=(2.0 * PT) ** 2, zorder=6, edgecolor="k", lw=0.3)
    cars = ax.scatter([], [], s=(3.4 * PT) ** 2, marker="s", zorder=3, edgecolor="k", linewidths=0.3)
    bus = ax.scatter([], [], s=(6.5 * PT) ** 2, marker="s", zorder=4, color="#ffd400", edgecolor="k", linewidths=1)
    ppl = ax.scatter([], [], s=(1.8 * PT) ** 2, marker="o", zorder=5, linewidths=0)
    title = ax.set_title("", fontsize=11, loc="left")
    ax.set_xlim(X0, X1); ax.set_ylim(Y0, Y1); ax.set_aspect("equal"); ax.axis("off")
    art[key] = (cars, bus, ppl, sig, title)
fig.legend(handles=[Line2D([], [], marker="s", ls="", ms=8, mfc="#ffd400", mec="k", label="автобус"),
                    Line2D([], [], marker="s", ls="", ms=6, mfc="#1f77b4", mec="k", label="машина едет"),
                    Line2D([], [], marker="s", ls="", ms=6, mfc="#d62728", mec="k", label="машина стоит"),
                    Line2D([], [], marker="o", ls="", ms=6, mfc="#444444", mec="#444444", label="пешеход идёт"),
                    Line2D([], [], marker="o", ls="", ms=6, mfc="#c2185b", mec="#c2185b", label="пешеход ждёт"),
                    Line2D([], [], lw=5, color="#c9a227", label="встречная автобусная полоса")],
           loc="upper center", bbox_to_anchor=(0.5, 1 - 0.45 / FIG_H), ncol=6, fontsize=9, frameon=False)
sup = fig.suptitle("", fontsize=13, y=1 - 0.12 / FIG_H)
hist = {k: {"cars": [], "peds": []} for k in RUNS}

def draw(i):
    if i == 0 and hist["fixed"]["cars"]:
        for h in hist.values():
            h["cars"].clear(); h["peds"].clear()
    out = []
    for key, (cars, bus, ppl, sig, title) in art.items():
        t, vehs, peds, states = frames[key][i]
        c = [v for v in vehs if not v[3]]; b = [v for v in vehs if v[3]]
        cars.set_offsets([(v[0], v[1]) for v in c] or np.empty((0, 2)))
        cars.set_facecolor(["#d62728" if v[2] < 0.5 else "#1f77b4" for v in c])
        bus.set_offsets([(v[0], v[1]) for v in b] or np.empty((0, 2)))
        ppl.set_offsets([(p[0], p[1]) for p in peds] or np.empty((0, 2)))
        ppl.set_facecolor(["#c2185b" if p[2] < 0.1 else "#444444" for p in peds])
        sig.set_facecolor([SIG.get(states[p[0]][p[1]], "#e00000") for p in sig_pts])
        hist[key]["cars"].append(sum(1 for v in vehs if v[2] < 0.5 and X0 < v[0] < X1 and not v[3]))
        hist[key]["peds"].append(sum(1 for p in peds if p[2] < 0.1))
        title.set_text(f"  {RUNS[key][0]}   |   стоят машин: в среднем {np.mean(hist[key]['cars']):.0f}   |   "
                       f"ждут пешеходов: в среднем {np.mean(hist[key]['peds']):.0f}")
        out += [cars, bus, ppl, sig, title]
    m, s = divmod(int(frames["fixed"][i][0] - START), 60)
    sup.set_text(f"Час пик с пешеходами: сеть «Чуй + Киевская» (центр участка)   {m}:{s:02d}")
    return out

out = Path("output") / "network_peds.gif"
n = min(len(f) for f in frames.values())
FuncAnimation(fig, draw, frames=range(0, n, 2)).save(out, writer=PillowWriter(fps=8), dpi=70)
print("Сохранено:", out, f"({out.stat().st_size / 1e6:.1f} МБ)")
