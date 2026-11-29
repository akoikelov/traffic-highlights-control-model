"""Перекрёсток пр. Чуй × ул. Лермонтова С ПЕШЕХОДАМИ: всё, что нужно ноутбуку 07_pedestrians.ipynb.

Что здесь есть:
    * сборка сети с тротуарами и пешеходными переходами (netconvert);
    * потоки пешеходов по переходам (данных нет, поэтому задаём несколько уровней);
    * потоки машин и автобусов из этапа 3 (переносим в новую сеть);
    * Max-Pressure, который умеет «видеть» пешеходов;
    * запуск симуляции и сбор метрик для машин, автобусов и пешеходов.
"""
import os, re, math, json, subprocess
from pathlib import Path
import numpy as np
import pandas as pd
import xml.etree.ElementTree as ET
import sumo, sumolib, traci

os.environ["SUMO_HOME"] = sumo.SUMO_HOME
BIN = Path(sumo.SUMO_HOME) / "bin"
HERE = Path(__file__).resolve().parent
WORK = HERE / "sumo"
NET = str(WORK / "ped.net.xml")
TLS_ID = "cluster_612158355_630733653"
S3 = HERE / "../stage3/sumo"


# ----------------------------------------------------------------------------
# Сеть с тротуарами
# ----------------------------------------------------------------------------
def build_net():
    """Та же карта, что на этапе 2, но netconvert дополнительно:
        --sidewalks.guess            добавляет тротуары вдоль дорог (до 72 км/ч, иначе Чуй останется без них),
        --crossings.guess            рисует пешеходные переходы на перекрёстках,
        --walkingareas               делает «площадки» на углах, где пешеходы ждут зелёного.
    Светофор при этом получает дополнительные сигналы для переходов."""
    res = subprocess.run([str(BIN / "netconvert"), "--osm-files", str(HERE / "../stage2/sumo/area_clip.osm.xml"),
                          "-o", NET, "--keep-edges.by-vclass", "passenger,bus", "--remove-edges.isolated",
                          "--geometry.remove", "--roundabouts.guess", "--ramps.guess", "--junctions.join",
                          "--tls.guess-signals", "--tls.join", "--tls.discard-simple", "--tls.default-type", "static",
                          "--output.street-names", "--output.original-names",
                          "--sidewalks.guess", "--sidewalks.guess.max-speed", "20",
                          "--crossings.guess", "--walkingareas"], capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(res.stderr[-1500:])
    return sumolib.net.readNet(NET, withPrograms=True)


def crossings_info():
    """Пешеходные переходы нашего светофора: id, какую дорогу пересекают, длина и номер сигнала."""
    root = ET.parse(NET).getroot()
    rows = {}
    for e in root.iter("edge"):
        if e.get("function") == "crossing" and e.get("id").startswith(f":{TLS_ID}"):
            lane = e.find("lane")
            rows[e.get("id")] = {"переход": e.get("id").split("_")[-1], "пересекает": e.get("crossingEdges"),
                                 "длина_м": round(float(lane.get("length")), 1)}
    for c in root.iter("connection"):
        if c.get("tl") == TLS_ID and c.get("to") in rows:
            rows[c.get("to")]["сигнал"] = int(c.get("linkIndex"))
            rows[c.get("to")]["площадка_ожидания"] = c.get("from")
    return pd.DataFrame([{"id": k, **v} for k, v in rows.items()])


# ----------------------------------------------------------------------------
# Пешеходы, машины, автобусы
# ----------------------------------------------------------------------------
# Куда ходят пешеходы. Тротуары идут вдоль рёбер дорог, поэтому «откуда» и «куда» задаём рёбрами:
#   северная сторона Чуй: 207558887#0 (запад) и 622875503#0 (восток),
#   южная сторона Чуй:   50434038#2 (запад) и 1245557769#0 (восток),
#   ул. Лермонтова:      -129850357#4 (подходит с севера).
PED_ROUTES = {
    "вдоль Чуй по северной стороне (через Лермонтова)": ("207558887#0", "622875503#0"),
    "через Чуй с запада": ("50434038#2", "207558887#0"),
    "через Чуй с востока": ("1245557769#0", "622875503#0"),
    "с Лермонтова на юг через Чуй": ("-129850357#4", "1245557769#0"),
}


def write_pedestrians(per_hour, end=4200, out=WORK / "peds.rou.xml"):
    """Потоки пешеходов. per_hour — сколько человек в час идёт по КАЖДОМУ из маршрутов PED_ROUTES
    (половина в одну сторону, половина в другую)."""
    lines = ['<routes>']
    k = 0
    for name, (a, b) in PED_ROUTES.items():
        for src, dst in ((a, b), (b, a)):
            if per_hour / 2 >= 1:
                lines.append(f'    <personFlow id="ped{k}" begin="0" end="{end}" personsPerHour="{per_hour / 2:.0f}" '
                             f'departPos="random">\n        <walk from="{src}" to="{dst}" arrivalPos="random"/>\n    </personFlow>')
            k += 1
    lines.append('</routes>')
    Path(out).write_text("\n".join(lines))
    return out


def write_vehicles(scale=1.0, end=4200, out=WORK / "vehicles.rou.xml"):
    """Машины и автобусы часа пик из этапа 3 (маршруты те же, рёбра в новой сети совпадают).
    scale умножает потоки легковых машин."""
    text = (S3 / "peak.rou.xml").read_text()
    text = re.sub(r'vehsPerHour="(\d+)"', lambda m: f'vehsPerHour="{float(m.group(1)) * scale:.0f}"', text)
    text = re.sub(r'end="\d+"', f'end="{end}"', text)
    Path(out).write_text(text)
    return out


def write_bus_stops(out=WORK / "bus_stops.add.xml"):
    """Остановки из этапа 3. В новой сети полоса _0 стала тротуаром, поэтому переносим остановки на полосу _1."""
    text = (S3 / "bus_stops.add.xml").read_text()
    text = re.sub(r'lane="([^"]+)_0"', r'lane="\1_1"', text)
    Path(out).write_text(text)
    return out


def phases_of(net):
    return [(p.duration, p.state) for p in list(net.getTLS(TLS_ID).getPrograms().values())[0].getPhases()]


def main_greens(phases):
    """Основные зелёные фазы: самые длинные фазы без жёлтого (у нас «Чуй едет» и «Лермонтова едет»)."""
    cand = [(d, i) for i, (d, s) in enumerate(phases) if "y" not in s]
    longest = max(d for d, _ in cand)
    return [i for d, i in cand if d >= longest * 0.5]


def write_program(phases, path, program_id="ctrl", kind="static"):
    lines = ['<additional>', f'    <tlLogic id="{TLS_ID}" type="{kind}" programID="{program_id}" offset="0">']
    if kind == "actuated":
        lines.append('        <param key="max-gap" value="3.0"/>')
    for p in phases:                                 # (длительность, состояние) или (длительность, мин, макс, состояние)
        if len(p) == 4:
            d, mn, mx, s = p
            extra = f' minDur="{mn}" maxDur="{mx}"'
        else:
            (d, s), extra = p, ""
        lines.append(f'        <phase duration="{d}"{extra} state="{s}"/>')
    lines += ['    </tlLogic>', '</additional>']
    Path(path).write_text("\n".join(lines))
    return path


# ----------------------------------------------------------------------------
# Max-Pressure с пешеходами
# ----------------------------------------------------------------------------
class MaxPressure:
    """Max-Pressure для программы с пешеходными фазами.

    Основные зелёные фазы (у нас две) «держим» сколько нужно. Чтобы переключиться, запускаем программу
    с текущей фазы дальше: SUMO сам проходит «пешеходный красный» и жёлтый и приходит к следующей
    основной фазе, где мы снова берём управление.

    Давление фазы = машины, стоящие на въездах, которым эта фаза даёт зелёный,
                    + ped_weight × пешеходы, которые ждут на переходах, открытых в этой фазе.
    ped_weight = 0 означает «пешеходов не видим» (обычный Max-Pressure)."""
    def __init__(self, conn, min_green=15, max_green=90, ped_weight=0.0, crossings=None):
        self.conn, self.min_green, self.max_green, self.w = conn, min_green, max_green, ped_weight
        logic = conn.trafficlight.getAllProgramLogics(TLS_ID)[-1]
        self.phases = [(p.duration, p.state) for p in logic.phases]
        self.greens = main_greens(self.phases)
        self.links = conn.trafficlight.getControlledLinks(TLS_ID)
        self.crossings = crossings if crossings is not None else pd.DataFrame(columns=["id", "сигнал", "площадка_ожидания"])
        self.since, self.holding = 0.0, True
        conn.trafficlight.setPhase(TLS_ID, self.greens[0])
        conn.trafficlight.setPhaseDuration(TLS_ID, 10_000)

    def waiting_peds(self, crossing_id, area):
        n = 0
        for p in self.conn.edge.getLastStepPersonIDs(area):
            if self.conn.person.getSpeed(p) < 0.1 and self.conn.person.getNextEdge(p) == crossing_id:
                n += 1
        return n

    def pressure(self, k):
        state, seen, total = self.phases[k][1], set(), 0.0
        for i, lk in enumerate(self.links):
            if lk and state[i] in "Gg" and not lk[0][0].startswith(":"):
                lane = lk[0][0]
                if lane not in seen:
                    seen.add(lane)
                    total += self.conn.lane.getLastStepHaltingNumber(lane)
        if self.w:
            for _, c in self.crossings.iterrows():
                if state[int(c["сигнал"])] in "Gg":
                    total += self.w * self.waiting_peds(c["id"], c["площадка_ожидания"])
        return total

    def step(self, now):
        tl = self.conn.trafficlight
        cur = tl.getPhase(TLS_ID)
        if not self.holding:                         # идёт переход (пешеходный красный, жёлтый)
            if cur in self.greens:
                tl.setPhaseDuration(TLS_ID, 10_000); self.holding, self.since = True, now
            return
        if now - self.since < self.min_green:
            return
        p = {k: self.pressure(k) for k in self.greens}
        other = max((k for k in self.greens if k != cur), key=p.get)
        if p[other] > p[cur] or now - self.since >= self.max_green:
            nxt = (cur + 1) % len(self.phases)
            tl.setPhase(TLS_ID, nxt); tl.setPhaseDuration(TLS_ID, self.phases[nxt][0])
            self.holding = False


# ----------------------------------------------------------------------------
# Запуск
# ----------------------------------------------------------------------------
def run(net, vehicles, peds, stops, program, controller=None, seed=1, end=4200, warmup=600, label="run",
        crossings=None, ped_weight=0.0):
    """controller: None (программа из файла) или 'maxpressure'."""
    trip = WORK / f"trip_{label}.xml"
    traci.start([str(BIN / "sumo"), "-n", NET, "-r", f"{vehicles},{peds}", "-a", f"{stops},{program}",
                 "--seed", str(seed), "-e", str(end), "--time-to-teleport", "300",
                 "--tripinfo-output", str(trip), "--tripinfo-output.write-unfinished", "true",
                 "--no-step-log", "true", "--no-warnings", "true"], label=label)
    conn = traci.getConnection(label)
    mp = MaxPressure(conn, ped_weight=ped_weight, crossings=crossings) if controller == "maxpressure" else None
    cx, cy = np.mean([c[0].getEdge().getToNode().getCoord() for c in net.getTLS(TLS_ID).getConnections()
                      if not c[0].getID().startswith(":")], axis=0)
    inside, bus_passes = {}, []
    try:
        while conn.simulation.getTime() < end:
            conn.simulationStep()
            now = conn.simulation.getTime()
            if mp:
                mp.step(now)
            for v in conn.vehicle.getIDList():
                if not v.startswith("bus"):
                    continue
                x, y = conn.vehicle.getPosition(v)
                d = math.hypot(x - cx, y - cy)
                if d < 150:
                    rec = inside.setdefault(v, {"t_in": now, "d_in": d, "d_min": d})
                    rec["t_out"], rec["d_out"], rec["d_min"] = now, d, min(rec["d_min"], d)
                elif v in inside:
                    rec = inside.pop(v)
                    if rec["t_in"] > warmup and rec["d_min"] < 40:
                        bus_passes.append({"move": v.split(".")[0][4:], "time_s": rec["t_out"] - rec["t_in"],
                                           "path_m": rec["d_in"] + rec["d_out"]})
        not_entered = conn.simulation.getMinExpectedNumber() - conn.vehicle.getIDCount() - conn.person.getIDCount()
    finally:
        conn.close()

    root = ET.parse(trip).getroot()
    trip.unlink(missing_ok=True)
    cars = pd.DataFrame([t.attrib for t in root.iter("tripinfo")])
    for c in ["depart", "timeLoss", "departDelay"]:
        cars[c] = cars[c].astype(float)
    cars = cars[cars["depart"] > warmup]
    walks = []
    for p in root.iter("personinfo"):
        if float(p.get("depart")) <= warmup:
            continue
        for w in p.iter("walk"):
            walks.append({"duration": float(w.get("duration")), "timeLoss": float(w.get("timeLoss")),
                          "routeLength": float(w.get("routeLength"))})
    walks = pd.DataFrame(walks)
    buses = pd.DataFrame(bus_passes)
    metrics = {"потери_машин_с": (cars["timeLoss"] + cars["departDelay"]).mean(),
               "автобус_проезд_с": buses["time_s"].mean() if len(buses) else np.nan,
               "пешеход_ожидание_с": walks["timeLoss"].mean() if len(walks) else np.nan,
               "пешеход_ожидание_p90_с": walks["timeLoss"].quantile(0.9) if len(walks) else np.nan,
               "проехало_машин": len(cars), "прошло_пешеходов": len(walks), "не_въехали": not_entered}
    return metrics, buses
