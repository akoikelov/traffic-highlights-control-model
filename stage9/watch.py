"""Открывает сеть «Чуй + Киевская» с пешеходами в окне SUMO (нужен XQuartz, как на этапе 2).

Запуск из папки stage9 (после ноутбука 09b_network_pedestrians.ipynb):
    uv run python watch.py              # Max-Pressure, 150 пешеходов/ч на маршрут, 30% водителей с навигатором
    uv run python watch.py fixed        # обычные светофоры
    uv run python watch.py actuated 0   # actuated, без пешеходов
Светофор: mp, mp_g60 (с гарантией пешеходу 60 с), actuated, fixed. Пешеходы: 150 или 0.
В окне нажмите ▶. Колёсиком мыши приближайте перекрёстки, чтобы увидеть людей.
"""
import sys
from pathlib import Path
import sumo, traci
import network_peds as npd
nw = npd.nw

args = [a for a in sys.argv[1:] if not a.startswith("--")]
CTRL = args[0] if args else "mp"
LEVEL = args[1] if len(args) > 1 else "150"
BINARY = "sumo" if "--no-gui" in sys.argv else "sumo-gui"
W = npd.WORK
nw.NET = npd.NET_PED
net, tls = nw.load_net()
cross = npd.crossings()
peds = W / f"peds_net_{LEVEL}.rou.xml"
for f in (peds, W / "demand_ped.rou.xml", W / "buses_ped.rou.xml", W / "fixed_ped.add.xml", W / "actuated_ped.add.xml"):
    if not f.exists():
        sys.exit(f"Нет файла {f.name}: сначала запустите ноутбук 09b_network_pedestrians.ipynb")
program = W / ("actuated_ped.add.xml" if CTRL == "actuated" else "fixed_ped.add.xml")
gui = W / "gui-settings.xml"
gui.write_text("""<viewsettings>
    <scheme name="real world"/>
    <viewport zoom="130" x="1550" y="280"/>
    <delay value="100"/>
</viewsettings>
""")
traci.start([str(Path(sumo.SUMO_HOME) / "bin" / BINARY), "-n", npd.NET_PED,
             "-r", f"{W / 'demand_ped.rou.xml'},{W / 'buses_ped.rou.xml'},{peds}",
             "-a", f"{W / 'bus_stops_ped.add.xml'},{program}", "--gui-settings-file", str(gui), "-e", "4200",
             "--device.rerouting.probability", "0.3", "--device.rerouting.period", "60",
             "--ignore-route-errors", "true", "--time-to-teleport", "300", "--no-step-log", "true", "--no-warnings", "true"])
mps = [npd.cp.MaxPressure(traci, t, cross, ped_max_wait=60 if CTRL == "mp_g60" else None)
       for t in tls["tls"]] if CTRL in ("mp", "mp_g60") else []
print(f"Светофор: {CTRL}, пешеходов: {LEVEL} в час на маршрут. Нажмите ▶ в окне SUMO.")
try:
    while traci.simulation.getTime() < 4200:
        traci.simulationStep()
        for mp in mps:
            mp.step(traci.simulation.getTime())
except traci.exceptions.FatalTraCIError:
    pass
finally:
    try:
        traci.close()
    except Exception:
        pass
