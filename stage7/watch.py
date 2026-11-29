"""Открывает перекрёсток Чуй × Лермонтова С ПЕШЕХОДАМИ в окне SUMO (нужен XQuartz, как на этапе 2).

Запуск из папки stage7:
    uv run python watch.py                    # Max-Pressure, который видит пешеходов, 250 пешеходов/ч на маршрут
    uv run python watch.py fixed_90           # обычный светофор 90 с
    uv run python watch.py mp 500             # Max-Pressure без учёта пешеходов, 500 пешеходов/ч на маршрут
Варианты светофора: fixed_now, fixed_90, actuated, mp, mp_ped.
В окне нажмите ▶. Пешеходы видны, если приблизить перекрёсток колёсиком мыши.
"""
import sys
from pathlib import Path
import sumo, traci
import peds

CTRL = sys.argv[1] if len(sys.argv) > 1 else "mp_ped"
LEVEL = int(sys.argv[2]) if len(sys.argv) > 2 and sys.argv[2].isdigit() else 250
BINARY = "sumo" if "--no-gui" in sys.argv else "sumo-gui"

net = peds.build_net()
crossings = peds.crossings_info()
phases = peds.phases_of(net)
d = {"fixed_now": (50, 92)}.get(CTRL, (41, 41))
program = peds.write_program([(dd, s) for dd, (_, s) in zip([d[0] - 5, 5, 4, d[1] - 5, 5, 4], phases)], peds.WORK / "watch_tls.add.xml")
if CTRL == "actuated":
    program = peds.write_program([(60, 15, 60, phases[0][1]), (5, 5, 5, phases[1][1]), (4, 4, 4, phases[2][1]),
                                  (60, 15, 60, phases[3][1]), (5, 5, 5, phases[4][1]), (4, 4, 4, phases[5][1])],
                                 peds.WORK / "watch_tls.add.xml", kind="actuated")
vehicles = peds.write_vehicles(out=peds.WORK / "watch_vehicles.rou.xml")
pedestrians = peds.write_pedestrians(LEVEL, out=peds.WORK / "watch_peds.rou.xml")
stops = peds.write_bus_stops()

import numpy as np
cx, cy = np.mean([c[0].getEdge().getToNode().getCoord() for c in net.getTLS(peds.TLS_ID).getConnections()
                  if not c[0].getID().startswith(":")], axis=0)
gui = Path("sumo/gui-settings.xml")                 # вид: перекрёсток крупно, реалистичные цвета, пауза 150 мс
gui.write_text(f"""<viewsettings>
    <scheme name="real world"/>
    <viewport zoom="350" x="{cx:.0f}" y="{cy + 20:.0f}"/>
    <delay value="150"/>
</viewsettings>
""")
traci.start([str(Path(sumo.SUMO_HOME) / "bin" / BINARY), "-n", peds.NET, "-r", f"{vehicles},{pedestrians}",
             "-a", f"{stops},{program}", "--gui-settings-file", str(gui), "-e", "4200",
             "--time-to-teleport", "300", "--no-step-log", "true", "--no-warnings", "true"])
mp = peds.MaxPressure(traci, ped_weight=1.0 if CTRL == "mp_ped" else 0.0, crossings=crossings) if CTRL in ("mp", "mp_ped") else None
print(f"Светофор: {CTRL}, пешеходов: {LEVEL} в час на маршрут. Нажмите ▶ в окне SUMO.")
try:
    while traci.simulation.getTime() < 4200:
        traci.simulationStep()
        if mp:
            mp.step(traci.simulation.getTime())
except traci.exceptions.FatalTraCIError:
    pass   # окно закрыли
finally:
    try:
        traci.close()
    except Exception:
        pass
