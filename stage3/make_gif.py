"""Рисует GIF-анимацию сценария из этапа 3 (машины, автобусы, остановки, сигналы светофора).

Запуск из папки stage3:
    uv run python make_gif.py            # час пик
    uv run python make_gif.py offpeak    # спокойное время
"""
import os, sys, math, json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Polygon
import sumo, sumolib, traci

SCEN = sys.argv[1] if len(sys.argv) > 1 else "peak"
START, SECONDS, STEP = 1500, 240, 0.5           # с какой секунды смотреть, сколько секунд, шаг симуляции
os.environ["SUMO_HOME"] = sumo.SUMO_HOME
BIN = Path(sumo.SUMO_HOME) / "bin"
NET = "../stage2/sumo/area.net.xml"
TLS_ID = json.load(open("../stage2/output/network_info.json"))["tls_id"]
net = sumolib.net.readNet(NET, withPrograms=True)
tls = net.getTLS(TLS_ID)
cx, cy = np.mean([c[0].getEdge().getToNode().getCoord() for c in tls.getConnections()], axis=0)

# --- запускаем симуляцию и записываем кадры ---
traci.start([str(BIN / "sumo"), "-c", f"sumo/{SCEN}.sumocfg", "--step-length", str(STEP),
             "--no-step-log", "true", "--no-warnings", "true", "--seed", "1"])
while traci.simulation.getTime() < START:
    traci.simulationStep()
links = traci.trafficlight.getControlledLinks(TLS_ID)
frames = []
for _ in range(int(SECONDS / STEP)):
    traci.simulationStep()
    vehs = []
    for v in traci.vehicle.getIDList():
        x, y = traci.vehicle.getPosition(v)
        vehs.append((x, y, traci.vehicle.getAngle(v), traci.vehicle.getSpeed(v), v.startswith("bus")))
    frames.append((traci.simulation.getTime(), vehs, traci.trafficlight.getRedYellowGreenState(TLS_ID)))
traci.close()

# --- рисуем ---
X0, X1, Y0, Y1 = cx - 260, cx + 260, cy - 45, cy + 230
FW = 12; PT = FW * 72 / (X1 - X0)                        # пунктов рисунка на 1 метр
fig, ax = plt.subplots(figsize=(FW, FW * (Y1 - Y0) / (X1 - X0) + 0.6))
bg = "#e8eee4"; fig.patch.set_facecolor(bg); ax.set_facecolor(bg)
fig.subplots_adjust(0, 0, 1, 0.9)
for e in net.getEdges():
    for lane in e.getLanes():
        xs, ys = zip(*lane.getShape())
        ax.plot(xs, ys, color="#7d7d7d", lw=lane.getWidth() * PT, solid_capstyle="butt", zorder=1)
        ax.plot(xs, ys, color="#a9a9a9", lw=0.4, ls=(0, (4, 6)), zorder=1.1)       # разметка
for n in net.getNodes():
    if len(n.getShape()) > 2:
        ax.add_patch(Polygon(n.getShape(), color="#7d7d7d", zorder=1))
# остановки
import xml.etree.ElementTree as ET
for bs in ET.parse("sumo/bus_stops.add.xml").getroot().iter("busStop"):
    lane = net.getLane(bs.get("lane"))
    sh = [sumolib.geomhelper.positionAtShapeOffset(lane.getShape(), p)
          for p in np.linspace(float(bs.get("startPos")), float(bs.get("endPos")), 5)]
    xs, ys = zip(*sh)
    ax.plot(xs, ys, color="#f4c430", lw=lane.getWidth() * PT * 1.1, alpha=0.45, zorder=1.2, solid_capstyle="butt")
    ax.text(np.mean(xs), np.mean(ys) + (14 if np.mean(ys) > cy + 8 else -16), "остановка", ha="center",
            fontsize=8, color="#8a6d00", zorder=5)
ax.text(cx - 20, cy + 120, "ул. Лермонтова", rotation=81, fontsize=10, color="#444", ha="right")
ax.text(cx + 140, cy + 30, "← пр. Чуй (на запад)", fontsize=10, color="#444")
ax.text(cx - 200, cy - 32, "пр. Чуй (на восток) →", fontsize=10, color="#444")

sig_pts = [(i, *net.getLane(lk[0][0]).getShape()[-1]) for i, lk in enumerate(links) if lk]
sig = ax.scatter([p[1] for p in sig_pts], [p[2] for p in sig_pts], s=(2.4 * PT) ** 2, zorder=6, edgecolor="k", lw=0.6)
cars = ax.scatter([], [], s=(3.6 * PT) ** 2, marker="s", zorder=3, edgecolor="k", linewidths=0.4)
buses = ax.scatter([], [], s=(7 * PT) ** 2, marker="s", zorder=4, color="#ffd400", edgecolor="k", linewidths=1.2)
title = ax.set_title("", fontsize=12, loc="left")
ax.set_xlim(X0, X1); ax.set_ylim(Y0, Y1); ax.set_aspect("equal"); ax.axis("off")
from matplotlib.lines import Line2D
ax.legend(handles=[Line2D([], [], marker="s", ls="", ms=8, mfc="#ffd400", mec="k", label="автобус"),
                   Line2D([], [], marker="s", ls="", ms=6, mfc="#1f77b4", mec="k", label="машина едет"),
                   Line2D([], [], marker="s", ls="", ms=6, mfc="#d62728", mec="k", label="машина стоит"),
                   Line2D([], [], marker="o", ls="", ms=7, mfc="#00c000", mec="k", label="сигнал светофора")],
          loc="upper right", fontsize=9, framealpha=0.9)
SIG = {"G": "#00c000", "g": "#90ee90", "y": "#ffd000", "r": "#e00000"}
name = {"peak": "Час пик", "offpeak": "Спокойное время"}.get(SCEN, SCEN)

def inside(x, y): return X0 < x < X1 and Y0 < y < Y1
def draw(i):
    t, vehs, state = frames[i]
    c = [v for v in vehs if not v[4]]; b = [v for v in vehs if v[4]]
    cars.set_offsets([(v[0], v[1]) for v in c] or np.empty((0, 2)))
    cars.set_facecolor(["#d62728" if v[3] < 0.5 else "#1f77b4" for v in c])
    buses.set_offsets([(v[0], v[1]) for v in b] or np.empty((0, 2)))
    sig.set_facecolor([SIG.get(state[k], "#e00000") for k, _, _ in sig_pts])
    stopped = sum(1 for v in vehs if v[3] < 0.5 and inside(v[0], v[1]))
    m, s = divmod(int(t - START), 60)
    title.set_text(f"  {name}, пр. Чуй × ул. Лермонтова   |   {m}:{s:02d}   |   стоят: {stopped}, "
                   f"автобусов в кадре: {sum(1 for v in b if inside(v[0], v[1]))}")
    return cars, buses, sig, title

out = Path("output") / f"simulation_{SCEN}.gif"
FuncAnimation(fig, draw, frames=len(frames)).save(out, writer=PillowWriter(fps=16), dpi=80)
print("Сохранено:", out, f"({out.stat().st_size / 1e6:.1f} МБ)")
