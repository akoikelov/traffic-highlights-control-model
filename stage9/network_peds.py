"""Сеть «Чуй + Киевская» С ПЕШЕХОДАМИ (этап 9 + подход этапа 8). Используется ноутбуком 09b_network_pedestrians.ipynb.

Берём всё из network.py (потоки, автобусы, навигатор, калибровку) и меняем:
    * сеть: тротуары, переходы, площадки ожидания (как на этапах 7–8);
    * пешеходы у каждого светофора на обеих улицах;
    * Max-Pressure для «пешеходных» программ из этапа 8 (может давать «гарантию пешеходу»).
"""
import sys, subprocess, math
from pathlib import Path
import numpy as np
import pandas as pd
import xml.etree.ElementTree as ET
import sumolib, traci

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE / "../stage8"))
import network as nw                          # этап 9 без пешеходов
import corridor_peds as cp                    # этап 8: Max-Pressure для пешеходных программ

WORK = nw.WORK
NET_PED = str(WORK / "network_ped.net.xml")


def build_net():
    """То же, что nw.build_net(), но netconvert ещё строит тротуары и переходы."""
    nw.build_net()                                   # обычная сеть нужна, чтобы найти рёбра для автобусной полосы
    types = ",".join(f"highway.{t}" for t in ["primary", "primary_link", "secondary", "secondary_link", "tertiary",
                                              "tertiary_link", "unclassified", "residential"])
    base = str(WORK / "network_ped0.net.xml")
    nw.run_cmd([str(nw.BIN / "netconvert"), "--osm-files", str(WORK / "network_clip.osm.xml"), "-o", base,
                "--keep-edges.by-type", types, "--remove-edges.isolated", "--geometry.remove", "--roundabouts.guess",
                "--ramps.guess", "--junctions.join", "--tls.guess-signals", "--tls.join", "--tls.discard-simple",
                "--tls.default-type", "static", "--output.street-names", "--output.original-names",
                "--sidewalks.guess", "--sidewalks.guess.max-speed", "20", "--crossings.guess", "--walkingareas"])
    # связь двусторонней части Киевской со встречной автобусной полосой — без номеров полос (в новой сети _0 это тротуар)
    con = (WORK / "kiev_buslane.con.xml").read_text()
    # в новой сети у ребра Киевской полоса _0 это тротуар, поэтому машинная полоса _1
    (WORK / "kiev_buslane_ped.con.xml").write_text(con.replace(' fromLane="0" toLane="0"', ' fromLane="1" toLane="0"'))
    nw.run_cmd([str(nw.BIN / "netconvert"), "--sumo-net-file", base, "--edge-files", str(WORK / "kiev_buslane.edg.xml"),
                "--connection-files", str(WORK / "kiev_buslane_ped.con.xml"), "-o", NET_PED, "--tls.rebuild"])
    nw.NET = NET_PED                                  # дальше все функции network.py работают с пешеходной сетью
    return nw.load_net()


def crossings():
    root = ET.parse(NET_PED).getroot()
    return pd.DataFrame([{"tls": c.get("tl"), "id": c.get("to"), "сигнал": int(c.get("linkIndex")), "площадка": c.get("from")}
                         for c in root.iter("connection")
                         if c.get("tl") and c.get("to", "").startswith(":") and "_c" in c.get("to")])


def main_edges(net, tid, street_name):
    """Рёбра главной улицы у светофора: въезд/выезд на восток и на запад."""
    out = {}
    for a, b, _ in net.getTLS(tid).getConnections():
        ea, eb = a.getEdge(), b.getEdge()
        if ea.getID().startswith(":") or ea.getName() != street_name or eb.getName() != street_name:
            continue
        if not ea.allows("passenger"):
            continue
        east = ea.getShape()[-1][0] > ea.getShape()[0][0]
        out["E_in" if east else "W_in"] = ea.getID()
        out["E_out" if east else "W_out"] = eb.getID()
    return out


def write_pedestrians(net, tls, per_hour, end=4200, out=WORK / "peds.rou.xml"):
    """У каждого светофора на Чуй и на Киевской до 3 маршрутов в обе стороны (через главную улицу и вдоль неё
    с двух сторон), per_hour человек в час на маршрут (число или словарь {tls: число})."""
    level = per_hour if isinstance(per_hour, dict) else {t: per_hour for t in tls["tls"]}
    lines, k = ['<routes>'], 0
    for _, r in tls.iterrows():
        if r["улица"] not in ("Чуй", "Киевская"):
            continue
        e = main_edges(net, r["tls"], nw.CHUY if r["улица"] == "Чуй" else nw.KIEV)
        cand = [(e.get("W_in"), e.get("E_out")), (e.get("E_in"), e.get("E_out")), (e.get("W_in"), e.get("W_out"))]
        if "W_in" not in e:                           # односторонняя Киевская: только вдоль по южной стороне и поперёк
            cand = [(e.get("E_in"), e.get("E_out"))]
        q = level.get(r["tls"], 0)
        street = "C" if r["улица"] == "Чуй" else "K"           # в id потока пишем улицу и тип маршрута,
        kinds = ["x", "a", "a"] if "W_in" in e else ["a"]       # чтобы потом считать ожидание отдельно
        for (a, b), kind in zip(cand, kinds):
            if not a or not b or a == b:
                continue
            for src, dst in ((a, b), (b, a)):
                if q / 2 >= 1:
                    lines.append(f'    <personFlow id="ped{street}{kind}{k}" begin="0" end="{end}" personsPerHour="{q / 2:.0f}" '
                                 f'departPos="random">\n        <walk from="{src}" to="{dst}" arrivalPos="random"/>\n    </personFlow>')
                k += 1
    lines.append('</routes>')
    Path(out).write_text("\n".join(lines))
    return out


def write_programs(net, tls, kind="static", out=WORK / "programs_ped.add.xml"):
    corridor = tls.rename(columns={})
    return cp.write_programs(net, corridor, kind=kind, out=out)


def run(net, tls, cross, demand, buses, peds, stops_file, programs, controller="fixed", ped_max_wait=None,
        rerouting=0.3, seed=1, end=4200, warmup=600, label="run", junction_x=None, mp_tls=None):
    """mp_tls — список светофоров под Max-Pressure (по умолчанию все, если controller='maxpressure')."""
    trip = WORK / f"trip_{label}.xml"
    args = [str(nw.BIN / "sumo"), "-n", NET_PED, "-r", f"{demand},{buses},{peds}", "-a", f"{stops_file},{programs}",
            "--seed", str(seed), "-e", str(end), "--time-to-teleport", "300", "--tripinfo-output", str(trip),
            "--no-step-log", "true", "--no-warnings", "true",
            "--ignore-route-errors", "true"]                 # пешеходный маршрут, для которого нет тротуара, просто пропускаем
    if rerouting:
        args += ["--device.rerouting.probability", str(rerouting), "--device.rerouting.period", "60",
                 "--device.rerouting.adaptation-steps", "18"]
    traci.start(args, label=label)
    conn = traci.getConnection(label)
    mp_set = list(tls["tls"]) if mp_tls is None else list(mp_tls)
    mps = [cp.MaxPressure(conn, t, cross, ped_max_wait=ped_max_wait) for t in mp_set] if controller == "maxpressure" else []
    last_x, crossings_bus = {}, []
    probes = nw.probe_edges(net)
    seen = {k: set() for k in probes}
    try:
        while conn.simulation.getTime() < end:
            conn.simulationStep()
            now = conn.simulation.getTime()
            for mp in mps:
                mp.step(now)
            if now > warmup:
                for k, e in probes.items():
                    if e:
                        seen[k].update(v for v in conn.edge.getLastStepVehicleIDs(e) if not v.startswith("bus"))
            if junction_x:
                for v in conn.vehicle.getIDList():
                    if not v.startswith("bus"):
                        continue
                    key = v[3:].split(".")[0]
                    x = conn.vehicle.getPosition(v)[0]
                    if v in last_x:
                        for i, xx in enumerate(junction_x[key.split("_")[0]]):
                            if (last_x[v] - xx) * (x - xx) < 0:
                                crossings_bus.append((v, key, i, now))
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
    walks = pd.DataFrame([{"id": p.get("id"), "timeLoss": float(w.get("timeLoss"))} for p in root.iter("personinfo")
                          if float(p.get("depart")) > warmup for w in p.iter("walk")])
    if len(walks):
        walks["kind"] = walks["id"].str[3:5]          # «Cx» = через Чуй, «Kx» = через Киевскую, «Ca»/«Ka» = вдоль улицы
    seg = []
    cr = pd.DataFrame(crossings_bus, columns=["bus", "route", "j", "t"])
    for (bus, key), g in cr.groupby(["bus", "route"]):
        if g["t"].min() < warmup:
            continue
        g = g.sort_values("t")
        for (a, ta), (b, tb) in zip(g[["j", "t"]].values[:-1], g[["j", "t"]].values[1:]):
            if abs(a - b) == 1:
                seg.append((key, int(a), int(b), tb - ta))
    seg = pd.DataFrame(seg, columns=["route", "from", "to", "time_s"])
    bus_total = seg.groupby(["route", "from", "to"])["time_s"].mean().groupby("route").sum() if len(seg) else pd.Series(dtype=float)
    return {"потери_машин_с": (cars["timeLoss"] + cars["departDelay"]).mean(),
            "автобус_весь_участок_с": bus_total.mean() if len(bus_total) else np.nan,
            "пешеход_ожидание_с": walks["timeLoss"].mean() if len(walks) else np.nan,
            "пешеход_ожидание_p90_с": walks["timeLoss"].quantile(0.9) if len(walks) else np.nan,
            "пешеход_через_Чуй_с": walks.loc[walks["kind"] == "Cx", "timeLoss"].mean() if len(walks) else np.nan,
            "пешеход_через_Чуй_p90_с": walks.loc[walks["kind"] == "Cx", "timeLoss"].quantile(0.9) if len(walks) else np.nan,
            "пешеход_через_Киевскую_с": walks.loc[walks["kind"] == "Kx", "timeLoss"].mean() if len(walks) else np.nan,
            "пешеход_вдоль_улиц_с": walks.loc[walks["kind"].str[1] == "a", "timeLoss"].mean() if len(walks) else np.nan,
            "проехало_машин": len(cars), "прошло_пешеходов": len(walks), "не_въехали": not_entered,
            "доля_на_Киевской": len(seen["Киевская"]) / max(1, len(seen["Киевская"]) + len(seen["Чуй"])),
            **{f"автобус_{k}_с": v for k, v in bus_total.items()}}


# ----------------------------------------------------------------------------
# Приоритет общественному транспорту (TSP, transit signal priority)
# ----------------------------------------------------------------------------
def approaching_buses(conn, lane, max_dist=150):
    """Автобусы на полосе, которые едут к стоп-линии (не стоят на остановке) и находятся ближе max_dist метров.
    Возвращает список (расстояние до стоп-линии, скорость)."""
    out = []
    length = conn.lane.getLength(lane)
    for v in conn.lane.getLastStepVehicleIDs(lane):
        if v.startswith("bus") and not conn.vehicle.isAtBusStop(v):
            d = length - conn.vehicle.getLanePosition(v)
            if d <= max_dist:
                out.append((d, conn.vehicle.getSpeed(v)))
    return out


class MaxPressureBus(cp.MaxPressure):
    """Max-Pressure с приоритетом автобусам: каждый автобус, подъезжающий к перекрёстку
    (ближе 150 м, не на остановке), добавляет к давлению своей фазы bus_weight «машин».
    Автобус везёт десятки людей, поэтому его время дороже времени одной машины."""
    default_weight = 10

    def __init__(self, *args, bus_weight=None, **kw):
        super().__init__(*args, **kw)
        self.bus_weight = bus_weight if bus_weight is not None else type(self).default_weight

    def pressure(self, k):
        total = super().pressure(k)
        state, seen = self.phases[k][1], set()
        for i, lk in enumerate(self.links):
            if lk and state[i] in "Gg" and not lk[0][0].startswith(":") and lk[0][0] not in seen:
                seen.add(lk[0][0])
                total += self.bus_weight * len(approaching_buses(self.conn, lk[0][0]))
        return total


class GreenExtension:
    """Приоритет для обычного или actuated светофора: если на зелёной полосе к перекрёстку подъезжает
    автобус и зелёный закончится раньше, чем он доедет, продлеваем зелёный (не больше чем на max_ext с
    и не больше одного раза за фазу). Так работает большинство реальных систем приоритета."""
    def __init__(self, conn, tid, max_ext=15):
        self.conn, self.tid, self.max_ext = conn, tid, max_ext
        logic = conn.trafficlight.getAllProgramLogics(tid)[-1]
        self.phases = [(p.duration, p.state) for p in logic.phases]
        self.links = conn.trafficlight.getControlledLinks(tid)
        self.extended_phase = None

    def step(self, now):
        tl = self.conn.trafficlight
        k = tl.getPhase(self.tid)
        d, state = self.phases[k]
        if not cp.is_main(d, state):
            self.extended_phase = None
            return
        if self.extended_phase == (k, tl.getNextSwitch(self.tid)):
            return
        remaining = tl.getNextSwitch(self.tid) - now
        need = 0.0
        for i, lk in enumerate(self.links):
            if lk and state[i] in "Gg" and not lk[0][0].startswith(":"):
                for dist, speed in approaching_buses(self.conn, lk[0][0]):
                    need = max(need, dist / max(speed, 4.0) + 2)
        if remaining < need <= remaining + self.max_ext:
            tl.setPhaseDuration(self.tid, need)
            self.extended_phase = (k, tl.getNextSwitch(self.tid))


def run_tsp(net, tls, cross, demand, buses, peds, stops_file, programs, mode, seed=1, end=4200, warmup=600,
            label="tsp", junction_x=None, rerouting=0.3, bus_weight=10):
    """Как run(), но с приоритетом автобусам. mode: 'mp_bus' (Max-Pressure с весом автобусов)
    или 'extend' (продление зелёного поверх программ из файла programs)."""
    import traci as _traci
    orig = cp.MaxPressure
    if mode == "mp_bus":
        MaxPressureBus.default_weight = bus_weight
        cp.MaxPressure = MaxPressureBus                       # run() создаёт контроллеры через cp.MaxPressure
        try:
            return run(net, tls, cross, demand, buses, peds, stops_file, programs, controller="maxpressure",
                       seed=seed, end=end, warmup=warmup, label=label, junction_x=junction_x, rerouting=rerouting)
        finally:
            cp.MaxPressure = orig

    class _Ext(orig):                                         # «контроллер», который только продлевает зелёный
        def __init__(self, conn, tid, cross, **kw):
            self.ext = GreenExtension(conn, tid)
        def step(self, now):
            self.ext.step(now)
    cp.MaxPressure = _Ext
    try:
        return run(net, tls, cross, demand, buses, peds, stops_file, programs, controller="maxpressure",
                   seed=seed, end=end, warmup=warmup, label=label, junction_x=junction_x, rerouting=rerouting)
    finally:
        cp.MaxPressure = orig
