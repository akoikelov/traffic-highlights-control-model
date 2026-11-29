"""Открывает коридор пр. Чуй С ПЕШЕХОДАМИ в окне SUMO (нужен XQuartz, как на этапе 2).

Запуск из папки stage8 (после ноутбука 08_corridor_pedestrians.ipynb):
    uv run python watch.py                 # actuated, пешеходов в центре больше (как в разделе 5)
    uv run python watch.py mp              # Max-Pressure
    uv run python watch.py none 150        # без координации, 150 пешеходов/ч на маршрут у всех перекрёстков
Светофор: actuated, mp, mp_g60 (Max-Pressure + гарантия пешеходу 60 с), none (без координации), wave (волна от Optuna).
Пешеходы: uneven (по умолчанию: центр 300, середина 120, восток 40), 150 или 0.
В окне нажмите ▶. Людей лучше разглядывать, приблизив перекрёсток колёсиком мыши.
"""
import sys, json
from pathlib import Path
import numpy as np
import sumo, traci
import corridor_peds as cp

CTRL = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("--") else "actuated"
PEDS = sys.argv[2] if len(sys.argv) > 2 and not sys.argv[2].startswith("--") else "uneven"
BINARY = "sumo" if "--no-gui" in sys.argv else "sumo-gui"
W = cp.WORK

net, corridor = cp.load_net()
cross = cp.crossings(net)
peds = W / ("peds_uneven.rou.xml" if PEDS == "uneven" else f"peds_{PEDS}.rou.xml")
for f in (peds, W / "demand.rou.xml", W / "buses.rou.xml", W / "fixed.add.xml", W / "actuated.add.xml"):
    if not f.exists():
        sys.exit(f"Нет файла {f.name}: сначала запустите ноутбук 08_corridor_pedestrians.ipynb")
program = W / ("actuated.add.xml" if CTRL == "actuated" else "fixed.add.xml")
offsets = None
if CTRL == "wave":
    cfg = json.load(open("../stage6/output/corridor.json"))
    name2offset = cfg["best_offsets"]["Час пик"]
    offsets = {t: name2offset[n.split(" (")[0]] for t, n in zip(corridor["tls"], corridor["перекрёсток"])}

x0 = corridor["x_м"].iloc[3]                         # начальный вид: у ул. Гоголя
y0 = np.mean([c[0].getEdge().getToNode().getCoord()[1] for c in net.getTLS(corridor["tls"].iloc[3]).getConnections()
              if not c[0].getID().startswith(":")])
gui = W / "gui-settings.xml"
gui.write_text(f"""<viewsettings>
    <scheme name="real world"/>
    <viewport zoom="200" x="{x0:.0f}" y="{y0:.0f}"/>
    <delay value="100"/>
</viewsettings>
""")
traci.start([str(Path(sumo.SUMO_HOME) / "bin" / BINARY), "-n", cp.NET,
             "-r", f"{W / 'demand.rou.xml'},{W / 'buses.rou.xml'},{peds}",
             "-a", f"{W / 'bus_stops.add.xml'},{program}", "--gui-settings-file", str(gui), "-e", "4200",
             "--time-to-teleport", "300", "--no-step-log", "true", "--no-warnings", "true"])
if offsets:
    cp.c6.apply_offsets(traci, net, offsets)
mps = []
if CTRL in ("mp", "mp_g60"):
    mps = [cp.MaxPressure(traci, t, cross, ped_max_wait=60 if CTRL == "mp_g60" else None) for t in corridor["tls"]]
print(f"Светофор: {CTRL}, пешеходы: {PEDS}. Нажмите ▶ в окне SUMO.")
try:
    while traci.simulation.getTime() < 4200:
        traci.simulationStep()
        for mp in mps:
            mp.step(traci.simulation.getTime())
except traci.exceptions.FatalTraCIError:
    pass   # окно закрыли
finally:
    try:
        traci.close()
    except Exception:
        pass
