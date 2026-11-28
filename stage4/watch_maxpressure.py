"""Открывает окно SUMO (sumo-gui), где светофором управляет Max-Pressure.

Запуск из папки stage4 (нужен XQuartz, как на этапе 2):
    uv run python watch_maxpressure.py            # час пик
    uv run python watch_maxpressure.py peak120    # пик +20% машин
Нажмите ▶ в окне. Закрыть: просто закройте окно.
"""
import os, sys
from pathlib import Path
import sumo, traci
from maxpressure import MaxPressure, approach_edges, NET

SCEN = sys.argv[1] if len(sys.argv) > 1 else "peak"
BINARY = "sumo" if "--no-gui" in sys.argv else "sumo-gui"
os.environ["SUMO_HOME"] = sumo.SUMO_HOME
traci.start([str(Path(sumo.SUMO_HOME) / "bin" / BINARY), "-n", NET, "-r", f"sumo/{SCEN}.rou.xml",
             "-a", f"../stage3/sumo/bus_stops.add.xml,sumo/tl_fixed_90_{SCEN}.add.xml",
             "--gui-settings-file", "../stage3/sumo/gui-settings.xml", "-e", "4200",
             "--no-step-log", "true", "--no-warnings", "true"])
mp = MaxPressure(approach_edges(f"sumo/{SCEN}.rou.xml"))
try:
    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        mp.step(traci.simulation.getTime())
except traci.exceptions.FatalTraCIError:
    pass   # окно закрыли
finally:
    try:
        traci.close()
    except Exception:
        pass
