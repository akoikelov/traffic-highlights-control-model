"""Коридор пр. Чуй (этап 6) С ПЕШЕХОДАМИ (как на этапе 7). Используется ноутбуком 08_corridor_pedestrians.ipynb.

Берём из этапа 6 почти всё (потоки машин, автобусы, сдвиги «волны»), меняем:
    * сеть: с тротуарами и пешеходными переходами;
    * добавляем потоки пешеходов у каждого перекрёстка;
    * Max-Pressure, который работает с «пешеходными» программами любого вида и может учитывать людей.
"""
import os, sys, re, math, subprocess
from pathlib import Path
import numpy as np
import pandas as pd
import xml.etree.ElementTree as ET
import sumo, sumolib, traci

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "../stage6"))
import corridor as c6                         # функции коридора из этапа 6

os.environ["SUMO_HOME"] = sumo.SUMO_HOME
BIN = Path(sumo.SUMO_HOME) / "bin"
WORK = HERE / "sumo"
NET = str(WORK / "corridor_ped.net.xml")
NAMES = ["Шопокова", "Ибраимова (запад)", "Ибраимова (восток)", "Гоголя", "Суюмбаева", "Айтматова",
         "Курманжан Датка", "Лермонтова"]


# ----------------------------------------------------------------------------
# Сеть
# ----------------------------------------------------------------------------
def build_net():
    """Сеть коридора как на этапе 6 + тротуары, переходы и площадки ожидания (как на этапе 7).
    Из-за тротуаров netconvert разделил перекрёсток Ибраимова на два светофора, поэтому их теперь 8."""
    road_types = ",".join(f"highway.{t}" for t in ["primary", "primary_link", "secondary", "secondary_link",
                                                   "tertiary", "tertiary_link", "unclassified", "residential"])
    res = subprocess.run([str(BIN / "netconvert"), "--osm-files", str(HERE / "../stage6/sumo/corridor_clip.osm.xml"),
                          "-o", NET, "--keep-edges.by-type", road_types, "--remove-edges.isolated", "--geometry.remove",
                          "--roundabouts.guess", "--ramps.guess", "--junctions.join", "--tls.guess-signals", "--tls.join",
                          "--tls.discard-simple", "--tls.default-type", "static", "--output.street-names",
                          "--output.original-names", "--sidewalks.guess", "--sidewalks.guess.max-speed", "20",
                          "--crossings.guess", "--walkingareas"], capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(res.stderr[-1500:])
    return load_net()


def load_net():
    net = sumolib.net.readNet(NET, withPrograms=True)
    x = {t.getID(): float(np.mean([c[0].getEdge().getToNode().getCoord()[0] for c in t.getConnections()
                                   if not c[0].getID().startswith(":")])) for t in net.getTrafficLights()}
    order = sorted(x, key=x.get)
    corridor = pd.DataFrame({"tls": order, "перекрёсток": NAMES[:len(order)], "x_м": [x[t] for t in order]})
    return net, corridor


def crossings(net):
    """Все пешеходные переходы светофоров коридора: светофор, id перехода, номер сигнала, площадка ожидания."""
    root = ET.parse(NET).getroot()
    rows = []
    for c in root.iter("connection"):
        if c.get("tl") and c.get("to", "").startswith(":") and "_c" in c.get("to"):
            rows.append({"tls": c.get("tl"), "id": c.get("to"), "сигнал": int(c.get("linkIndex")), "площадка": c.get("from")})
    return pd.DataFrame(rows)


def chuy_edges(net, tid):
    """Рёбра Чуй у светофора: въезд и выезд на восток (южная сторона) и на запад (северная)."""
    out = {}
    for a, b, _ in net.getTLS(tid).getConnections():
        ea, eb = a.getEdge(), b.getEdge()
        if ea.getID().startswith(":") or ea.getName() not in (c6.CHUY, "Чуй проспект"):
            continue
        if eb.getName() not in (c6.CHUY, "Чуй проспект"):
            continue
        east = ea.getShape()[-1][0] > ea.getShape()[0][0]
        out["E_in" if east else "W_in"] = ea.getID()
        out["E_out" if east else "W_out"] = eb.getID()
    return out


# ----------------------------------------------------------------------------
# Потоки
# ----------------------------------------------------------------------------
def write_pedestrians(net, corridor, per_hour, end=4200, out=WORK / "peds.rou.xml"):
    """У каждого светофора 3 пешеходных маршрута (в обе стороны), по per_hour человек в час на маршрут.
    per_hour — одно число для всех светофоров или словарь {tls: число}, если у перекрёстков разный поток.
    Маршруты:
        через Чуй (с северной стороны на южную), вдоль Чуй по южной стороне, вдоль Чуй по северной стороне
        (два последних пересекают поперечную улицу)."""
    lines, k = ['<routes>'], 0
    level = per_hour if isinstance(per_hour, dict) else {t: per_hour for t in corridor["tls"]}
    for tid in corridor["tls"]:
        per_hour_here = level.get(tid, 0)
        e = chuy_edges(net, tid)
        routes = [(e.get("W_in"), e.get("E_out")), (e.get("E_in"), e.get("E_out")), (e.get("W_in"), e.get("W_out"))]
        for a, b in routes:
            if not a or not b or a == b:
                continue
            for src, dst in ((a, b), (b, a)):
                if per_hour_here / 2 >= 1:
                    lines.append(f'    <personFlow id="ped{k}" begin="0" end="{end}" personsPerHour="{per_hour_here / 2:.0f}" '
                                 f'departPos="random">\n        <walk from="{src}" to="{dst}" arrivalPos="random"/>\n    </personFlow>')
                k += 1
    lines.append('</routes>')
    Path(out).write_text("\n".join(lines))
    return out


def bus_stops(out=WORK / "bus_stops.add.xml"):
    """Остановки из этапа 6: полоса _0 стала тротуаром, переносим на _1."""
    text = (HERE / "../stage6/sumo/bus_stops.add.xml").read_text()
    Path(out).write_text(re.sub(r'lane="([^"]+)_0"', r'lane="\1_1"', text))
    return {m.group(2): m.group(1) for m in re.finditer(r'busStop id="([^"]+)" lane="([^"]+)_1"', Path(out).read_text())}


# ----------------------------------------------------------------------------
# Программы
# ----------------------------------------------------------------------------
def phases_of(net, tid):
    return [(p.duration, p.state) for p in list(net.getTLS(tid).getPrograms().values())[0].getPhases()]


def is_main(d, s):
    """Основная зелёная фаза: без жёлтого и не короче 10 с (5-секундные «пешеходам дойти» и короткие
    фазы поворотов основными не считаем)."""
    return "y" not in s and d >= 10


def write_programs(net, corridor, kind="static", out=WORK / "programs.add.xml"):
    """kind — 'static' или 'actuated' для всех светофоров, или словарь {tls: 'static'/'actuated'},
    если у разных светофоров разный тип (смешанная схема)."""
    lines = ['<additional>']
    kinds = kind if isinstance(kind, dict) else {t: kind for t in corridor["tls"]}
    for tid in corridor["tls"]:
        kind = kinds.get(tid, "static")
        ph = phases_of(net, tid)
        lines.append(f'    <tlLogic id="{tid}" type="{kind}" programID="ctrl" offset="0">')
        if kind == "actuated":
            lines.append('        <param key="max-gap" value="3.0"/>')
        for d, s in ph:
            if kind == "actuated" and is_main(d, s):
                lines.append(f'        <phase duration="{d}" minDur="15" maxDur="{max(15, round(d * 1.5))}" state="{s}"/>')
            else:
                lines.append(f'        <phase duration="{d}" state="{s}"/>')
        lines.append('    </tlLogic>')
    lines.append('</additional>')
    Path(out).write_text("\n".join(lines))
    return out


class MaxPressure:
    """Max-Pressure для «пешеходной» программы любого вида (2, 3 или 4 основные фазы).
    Основные зелёные держим сколько нужно; чтобы переключиться, запускаем программу дальше: SUMO сам
    проходит «пешеходам дойти», жёлтый и короткие фазы поворотов до следующей основной фазы.
    Давление фазы = стоящие машины на её въездах + ped_weight × ждущие пешеходы у её переходов."""
    def __init__(self, conn, tid, cross, min_green=15, max_green=90, ped_weight=0.0, ped_max_wait=None):
        self.conn, self.tid, self.min_green, self.max_green, self.w = conn, tid, min_green, max_green, ped_weight
        self.ped_max_wait = ped_max_wait     # «гарантия пешеходам»: переключить, если кто-то ждёт дольше этого
        logic = conn.trafficlight.getAllProgramLogics(tid)[-1]
        self.phases = [(p.duration, p.state) for p in logic.phases]
        self.mains = [i for i, (d, s) in enumerate(self.phases) if is_main(d, s)]
        self.links = conn.trafficlight.getControlledLinks(tid)
        self.cross = cross[cross["tls"] == tid]
        self.since, self.holding = 0.0, True
        conn.trafficlight.setPhase(tid, self.mains[0]); conn.trafficlight.setPhaseDuration(tid, 10_000)

    def pressure(self, k):
        state, seen, total = self.phases[k][1], set(), 0.0
        for i, lk in enumerate(self.links):
            if lk and state[i] in "Gg" and not lk[0][0].startswith(":") and lk[0][0] not in seen:
                seen.add(lk[0][0]); total += self.conn.lane.getLastStepHaltingNumber(lk[0][0])
        if self.w:
            for _, c in self.cross.iterrows():
                if state[c["сигнал"]] in "Gg":
                    total += self.w * sum(1 for p in self.conn.edge.getLastStepPersonIDs(c["площадка"])
                                          if self.conn.person.getSpeed(p) < 0.1 and self.conn.person.getNextEdge(p) == c["id"])
        return total

    def longest_ped_wait(self, k):
        """Сколько секунд уже ждёт самый «терпеливый» пешеход у переходов, открытых в фазе k."""
        state, best = self.phases[k][1], 0.0
        for _, c in self.cross.iterrows():
            if state[c["сигнал"]] in "Gg":
                for p in self.conn.edge.getLastStepPersonIDs(c["площадка"]):
                    if self.conn.person.getNextEdge(p) == c["id"]:
                        best = max(best, self.conn.person.getWaitingTime(p))
        return best

    def step(self, now):
        tl = self.conn.trafficlight
        cur = tl.getPhase(self.tid)
        if not self.holding:
            if cur in self.mains:
                tl.setPhaseDuration(self.tid, 10_000); self.holding, self.since = True, now
            return
        if now - self.since < self.min_green:
            return
        p = {k: self.pressure(k) for k in self.mains}
        others = [k for k in self.mains if k != cur]
        ped_urgent = bool(self.ped_max_wait) and others and \
            max(self.longest_ped_wait(k) for k in others) > self.ped_max_wait
        if others and (max(p[k] for k in others) > p.get(cur, 0) or now - self.since >= self.max_green or ped_urgent):
            nxt = (cur + 1) % len(self.phases)
            tl.setPhase(self.tid, nxt); tl.setPhaseDuration(self.tid, self.phases[nxt][0])
            self.holding = False


# ----------------------------------------------------------------------------
# Запуск
# ----------------------------------------------------------------------------
def run(net, corridor, cross, demand, buses, peds, stops_file, programs, controller="fixed", offsets=None,
        ped_weight=0.0, ped_max_wait=None, seed=1, end=4200, warmup=600, label="run", mp_tls=None):
    """controller='maxpressure' — Max-Pressure на светофорах mp_tls (по умолчанию на всех).
    ped_max_wait — число для всех или словарь {tls: секунды} («гарантия пешеходу»; None = без гарантии)."""
    trip = WORK / f"trip_{label}.xml"
    traci.start([str(BIN / "sumo"), "-n", NET, "-r", f"{demand},{buses},{peds}", "-a", f"{stops_file},{programs}",
                 "--seed", str(seed), "-e", str(end), "--time-to-teleport", "300", "--tripinfo-output", str(trip),
                 "--no-step-log", "true", "--no-warnings", "true"], label=label)
    conn = traci.getConnection(label)
    if offsets:
        c6.apply_offsets(conn, net, offsets)
    mp_set = list(corridor["tls"]) if mp_tls is None else list(mp_tls)
    waits = ped_max_wait if isinstance(ped_max_wait, dict) else {t: ped_max_wait for t in mp_set}
    mps = [MaxPressure(conn, t, cross, ped_weight=ped_weight, ped_max_wait=waits.get(t))
           for t in mp_set] if controller == "maxpressure" else []
    xj = dict(zip(corridor["tls"], corridor["x_м"]))
    last_x, crossings_bus = {}, []
    try:
        while conn.simulation.getTime() < end:
            conn.simulationStep()
            now = conn.simulation.getTime()
            for mp in mps:
                mp.step(now)
            for v in conn.vehicle.getIDList():
                if v.startswith("bus"):
                    x = conn.vehicle.getPosition(v)[0]
                    if v in last_x:
                        for tid, xx in xj.items():
                            if (last_x[v] - xx) * (x - xx) < 0:
                                crossings_bus.append((v, v[3], tid, now))
                    last_x[v] = x
        not_entered = conn.simulation.getMinExpectedNumber() - conn.vehicle.getIDCount() - conn.person.getIDCount()
    finally:
        conn.close()

    root = ET.parse(trip).getroot(); trip.unlink(missing_ok=True)
    trips = pd.DataFrame([t.attrib for t in root.iter("tripinfo")])
    for c in ["depart", "duration", "timeLoss", "departDelay"]:
        trips[c] = trips[c].astype(float)
    trips = trips[trips["depart"] > warmup]
    cars = trips[~trips["id"].str.startswith("bus")]
    ends = [c6.main_route(net, "E")[-1], c6.main_route(net, "W")[-1]]
    through = cars[cars["id"].str.startswith("main_") & cars["arrivalLane"].str.rsplit("_", n=1).str[0].isin(ends)]
    walks = pd.DataFrame([{"timeLoss": float(w.get("timeLoss"))} for p in root.iter("personinfo")
                          if float(p.get("depart")) > warmup for w in p.iter("walk")])
    cr = pd.DataFrame(crossings_bus, columns=["bus", "dir", "tls", "t"])
    order = list(corridor["tls"])
    seg = []
    for (bus, d), g in cr.groupby(["bus", "dir"]):
        if g["t"].min() < warmup:
            continue
        g = g.sort_values("t")
        for (a, ta), (b, tb) in zip(g[["tls", "t"]].values[:-1], g[["tls", "t"]].values[1:]):
            if abs(order.index(a) - order.index(b)) == 1:
                seg.append((d, a, b, tb - ta))
    seg = pd.DataFrame(seg, columns=["dir", "from", "to", "time_s"])
    return {"потери_машин_с": (cars["timeLoss"] + cars["departDelay"]).mean(),
            "транзит_на_восток_с": through[through["id"].str.startswith("main_E")]["duration"].mean(),
            "транзит_на_запад_с": through[through["id"].str.startswith("main_W")]["duration"].mean(),
            "автобус_коридор_с": seg.groupby(["dir", "from", "to"])["time_s"].mean().groupby("dir").sum().mean() if len(seg) else np.nan,
            "пешеход_ожидание_с": walks["timeLoss"].mean() if len(walks) else np.nan,
            "пешеход_ожидание_p90_с": walks["timeLoss"].quantile(0.9) if len(walks) else np.nan,
            "проехало_машин": len(cars), "прошло_пешеходов": len(walks), "не_въехали": not_entered}
