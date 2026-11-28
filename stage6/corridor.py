"""Коридор из 7 светофоров на пр. Чуй (от ул. Шопокова до ул. Лермонтова): всё, что нужно для симуляции.

Здесь собраны функции, которые использует ноутбук 06_corridor.ipynb:
    * описание коридора (светофоры, въезды, выезды);
    * потоки машин «откуда → куда» и автобусы;
    * программы светофоров: фиксированная, «зелёная волна» (сдвиги), actuated;
    * Max-Pressure для перекрёстка с любым числом фаз;
    * запуск симуляции и сбор метрик.
"""
import os, re, math, subprocess, sys, json
from pathlib import Path
import numpy as np
import pandas as pd
import xml.etree.ElementTree as ET
import sumo, sumolib, traci

os.environ["SUMO_HOME"] = sumo.SUMO_HOME
BIN = Path(sumo.SUMO_HOME) / "bin"
TOOLS = Path(sumo.SUMO_HOME) / "tools"
HERE = Path(__file__).resolve().parent
WORK = HERE / "sumo"
NET = str(WORK / "corridor.net.xml")
CHUY = "Чүй проспекти"

# Перекрёстки коридора с запада на восток (в таком порядке они идут по координате x)
NAMES = ["Шопокова", "Ибраимова", "Гоголя", "Суюмбаева", "Айтматова", "Курманжан Датка", "Лермонтова"]

MAIN_IN_E = "-1296319308#1"    # въезд на Чуй с запада (едут на восток)
MAIN_IN_W = "622875503#0"      # въезд на Чуй с востока (едут на запад)


# ----------------------------------------------------------------------------
# Сеть и коридор
# ----------------------------------------------------------------------------
def load_net():
    """Читаем сеть и собираем описание коридора: светофоры по порядку и их координата x вдоль Чуй."""
    net = sumolib.net.readNet(NET, withPrograms=True)
    tls_ids = [t.getID() for t in net.getTrafficLights()]
    x = {}
    for tid in tls_ids:
        pts = [c[0].getEdge().getToNode().getCoord() for c in net.getTLS(tid).getConnections()]
        x[tid] = float(np.mean([p[0] for p in pts]))
    order = sorted(tls_ids, key=lambda t: x[t])
    names = dict(zip(order, NAMES))
    corridor = pd.DataFrame({"tls": order, "перекрёсток": [names[t] for t in order], "x_м": [x[t] for t in order]})
    corridor["до_следующего_м"] = corridor["x_м"].diff().shift(-1)
    return net, corridor


def main_route(net, direction):
    """Маршрут по Чуй через весь коридор: direction = 'E' (на восток) или 'W' (на запад)."""
    start = net.getEdge(MAIN_IN_E if direction == "E" else MAIN_IN_W)
    chuy = [e for e in net.getEdges() if e.getName() in (CHUY, "Чуй проспект")]
    goes_east = lambda e: e.getShape()[-1][0] > e.getShape()[0][0]
    cand = [e for e in chuy if goes_east(e) == (direction == "E")]
    end = max(cand, key=lambda e: e.getShape()[-1][0] * (1 if direction == "E" else -1))
    path, _ = net.getShortestPath(start, end)
    return [e.getID() for e in path]


def _walk(edge, back):
    """Идём по той же улице назад (back=True) или вперёд до края карты, не разворачиваясь."""
    cur = edge
    while True:
        if back:
            nxt = [i for i in cur.getIncoming() if i.getName() == cur.getName() and i.getFromNode() != cur.getToNode()]
        else:
            nxt = [o for o in cur.getOutgoing() if o.getName() == cur.getName() and o.getToNode() != cur.getFromNode()]
        if not nxt:
            return cur
        cur = nxt[0]


def side_streets(net, corridor):
    """Поперечные улицы у каждого светофора: откуда на них въезжают (край карты) и куда с них уезжают.
    Возвращает таблицу: перекрёсток, улица, сторона (север/юг), въезд (ребро на краю карты или None),
    выезд (ребро на краю карты или None), полос."""
    rows = {}
    for tid, name in zip(corridor["tls"], corridor["перекрёсток"]):
        tl = net.getTLS(tid)
        for in_l, out_l, _ in tl.getConnections():
            for e, incoming in ((in_l.getEdge(), True), (out_l.getEdge(), False)):
                if e.getName() in (CHUY, "Чуй проспект") or not e.getName():
                    continue
                (x1, y1), (x2, y2) = e.getShape()[0], e.getShape()[-1]
                goes_south = y2 < y1
                side = ("север" if goes_south else "юг") if incoming else ("юг" if goes_south else "север")
                key = (name, side)
                r = rows.setdefault(key, {"перекрёсток": name, "улица": e.getName(), "сторона": side,
                                          "въезд": None, "выезд": None, "полос": 1})
                if incoming:
                    r["въезд"] = _walk(e, back=True).getID(); r["полос"] = e.getLaneNumber()
                else:
                    r["выезд"] = _walk(e, back=False).getID()
    return pd.DataFrame(rows.values())


def write_demand(net, sides, q_main_E, q_main_W, q_side, turn, end=4200, speed_factor=1.0, out=WORK / "demand.rou.xml"):
    """Потоки машин «откуда → куда» (SUMO сам прокладывает кратчайший маршрут):
        q_main_E, q_main_W — машин в час въезжает на Чуй с запада / с востока.
            Доля turn из них сворачивает на поперечные улицы (поровну на каждую), остальные едут до конца Чуй;
        q_side — машин в час с поперечной улицы на одну полосу. Из них 40% едут прямо через Чуй
            (если на другой стороне есть улица), по 30% сворачивают на Чуй направо и налево и едут до конца;
        speed_factor — во сколько раз водители едут медленнее разрешённой скорости (1.0 = ровно 60 км/ч на Чуй)."""
    E_in, W_in = MAIN_IN_E, MAIN_IN_W
    E_out, W_out = main_route(net, "E")[-1], main_route(net, "W")[-1]
    exits = [r for _, r in sides.iterrows() if pd.notna(r["выезд"])]
    flows = []
    for d, src, dst, q in (("E", E_in, E_out, q_main_E), ("W", W_in, W_out, q_main_W)):
        flows.append((f"main_{d}", src, dst, q * (1 - turn)))
        for k, r in enumerate(exits):
            flows.append((f"mainturn_{d}{k}", src, r["выезд"], q * turn / len(exits)))
    for k, r in sides.iterrows():
        if pd.isna(r["въезд"]):
            continue
        q = q_side * r["полос"]
        opposite = sides[(sides["перекрёсток"] == r["перекрёсток"]) & (sides["сторона"] != r["сторона"])]
        straight = opposite["выезд"].iloc[0] if len(opposite) and pd.notna(opposite["выезд"].iloc[0]) else None
        share_turn = 0.3 if straight else 0.5
        if straight:
            flows.append((f"side{k}_s", r["въезд"], straight, q * 0.4))
        flows.append((f"side{k}_E", r["въезд"], E_out, q * share_turn))
        flows.append((f"side{k}_W", r["въезд"], W_out, q * share_turn))
    lines = ['<routes>', f'    <vType id="car" vClass="passenger" sigma="0.5" speedFactor="{speed_factor:.2f}"/>']
    for fid, a, b, q in flows:
        if q >= 1:
            lines.append(f'    <flow id="{fid}" type="car" from="{a}" to="{b}" begin="0" end="{end}" '
                         f'vehsPerHour="{q:.1f}" departLane="best" departSpeed="max"/>')
    lines.append('</routes>')
    Path(out).write_text("\n".join(lines))
    return out


def write_buses(net, stops_on_edge, per_hour=20, dwell=20, end=4200, speed_factor=1.0, out=WORK / "buses.rou.xml"):
    """Автобусы по Чуй через весь коридор в обе стороны, с остановками из датасета."""
    lines = ['<routes>', f'    <vType id="bus" vClass="bus" length="12" sigma="0.3" color="1,0.8,0" speedFactor="{speed_factor:.2f}"/>']
    for d in ("E", "W"):
        route = main_route(net, d)
        stops = "".join(f'<stop busStop="{stops_on_edge[e]}" duration="{dwell}"/>' for e in route if e in stops_on_edge)
        lines.append(f'    <route id="bus_{d}" edges="{" ".join(route)}"/>')
        lines.append(f'    <flow id="bus{d}" type="bus" route="bus_{d}" begin="0" end="{end}" '
                     f'period="{3600 / per_hour:.1f}" departLane="best">{stops}</flow>')
    lines.append('</routes>')
    Path(out).write_text("\n".join(lines))
    return out


# ----------------------------------------------------------------------------
# Программы светофоров
# ----------------------------------------------------------------------------
def phases_of(net, tid):
    return [(p.duration, p.state) for p in list(net.getTLS(tid).getPrograms().values())[0].getPhases()]


def chuy_green_phase(net, tid):
    """Номер фазы, в которой Чуй едет прямо (больше всего зелёных сигналов у подъездов с Чуй)."""
    tl = net.getTLS(tid)
    chuy_links = [i for in_l, out_l, i in tl.getConnections()
                  if in_l.getEdge().getName() in (CHUY, "Чуй проспект") and out_l.getEdge().getName() in (CHUY, "Чуй проспект")]
    phases = phases_of(net, tid)
    return int(np.argmax([sum(st[i] == "G" for i in chuy_links) for _, st in phases]))


def chuy_links(net, tid, direction):
    """Номера сигналов светофора, которые пропускают машины по Чуй прямо в направлении direction ('E' или 'W')."""
    out = []
    for a, b, i in net.getTLS(tid).getConnections():
        ea, eb = a.getEdge(), b.getEdge()
        if ea.getName() in (CHUY, "Чуй проспект") and eb.getName() in (CHUY, "Чуй проспект"):
            east = ea.getShape()[-1][0] - ea.getShape()[-2][0] > 0
            if east == (direction == "E"):
                out.append(i)
    return out


def green_seconds(net, corridor):
    """Сколько секунд за цикл у Чуй зелёный в каждую сторону (хотя бы на одной полосе прямо)."""
    rows = []
    for tid, name in zip(corridor["tls"], corridor["перекрёсток"]):
        ph = phases_of(net, tid)
        row = {"перекрёсток": name, "цикл_с": sum(d for d, _ in ph), "фаз": len(ph)}
        for d in ("E", "W"):
            links = chuy_links(net, tid, d)
            row[f"зелёный_на_{'восток' if d == 'E' else 'запад'}_с"] = sum(
                dur for dur, st in ph if any(st[i] in "Gg" for i in links))
        rows.append(row)
    return pd.DataFrame(rows)


def is_yellow(state):
    return "y" in state


def write_programs(net, corridor, kind="static", cycle=None, out=WORK / "programs.add.xml"):
    """Пишем программы всех светофоров коридора.
    kind='static'   — фиксированные (если задан cycle, растягиваем зелёные под новую длину цикла);
    kind='actuated' — те же фазы, но зелёный от 10 с до 1,5×исходного, продлевается, пока едут машины."""
    lines = ['<additional>']
    for tid in corridor["tls"]:
        ph = phases_of(net, tid)
        if cycle:
            fixed = sum(d for d, s in ph if is_yellow(s))
            green = sum(d for d, s in ph if not is_yellow(s))
            k = (cycle - fixed) / green
            ph = [(d if is_yellow(s) else max(5, round(d * k)), s) for d, s in ph]
        if kind == "static":
            lines.append(f'    <tlLogic id="{tid}" type="static" programID="ctrl" offset="0">')
            lines += [f'        <phase duration="{d}" state="{s}"/>' for d, s in ph]
        else:
            lines.append(f'    <tlLogic id="{tid}" type="actuated" programID="ctrl" offset="0">')
            lines.append('        <param key="max-gap" value="3.0"/>')
            lines += [f'        <phase duration="{d}" minDur="{d if is_yellow(s) else min(10, d)}" '
                      f'maxDur="{d if is_yellow(s) else max(10, round(d * 1.5))}" state="{s}"/>' for d, s in ph]
        lines.append('    </tlLogic>')
    lines.append('</additional>')
    Path(out).write_text("\n".join(lines))
    return out


def apply_offsets(conn, net, offsets):
    """Сдвигаем программы светофоров: в момент offsets[tid] (по модулю цикла) у Чуй начинается зелёный.
    Делаем это один раз в начале симуляции: ставим каждому светофору нужную фазу и остаток её времени."""
    for tid, off in offsets.items():
        ph = [(conn.trafficlight.getAllProgramLogics(tid)[-1].phases[i].duration,
               conn.trafficlight.getAllProgramLogics(tid)[-1].phases[i].state)
              for i in range(len(conn.trafficlight.getAllProgramLogics(tid)[-1].phases))]
        cycle = sum(d for d, _ in ph)
        k0 = chuy_green_phase(net, tid)
        # позиция в цикле, если отсчитывать от начала зелёного Чуй
        pos = (-off) % cycle
        k, t = k0, pos
        while t >= ph[k][0]:
            t -= ph[k][0]
            k = (k + 1) % len(ph)
        conn.trafficlight.setPhase(tid, k)
        conn.trafficlight.setPhaseDuration(tid, ph[k][0] - t)


def green_wave_offsets(corridor, direction="E", speed_kmh=40):
    """«Зелёная волна»: зелёный на каждом следующем перекрёстке включается тогда,
    когда до него доезжает машина, отъехавшая от предыдущего на зелёный со скоростью speed_kmh."""
    v = speed_kmh / 3.6
    x = corridor["x_м"].values
    dist = x - x[0] if direction == "E" else x[-1] - x
    return dict(zip(corridor["tls"], dist / v))


class MaxPressure:
    """Max-Pressure для перекрёстка с любым числом фаз.
    Давление фазы = Σ по её зелёным направлениям (стоят на въездной полосе − стоят на выездной полосе).
    Раз в секунду: если давление другой зелёной фазы больше, чем у текущей, и текущая горит ≥ min_green,
    переключаемся через жёлтую фазу, которая идёт в программе после текущей."""
    def __init__(self, conn, tid, min_green=10, max_green=90):
        self.conn, self.tid, self.min_green, self.max_green = conn, tid, min_green, max_green
        logic = conn.trafficlight.getAllProgramLogics(tid)[-1]
        self.phases = [(p.duration, p.state) for p in logic.phases]
        self.links = conn.trafficlight.getControlledLinks(tid)
        self.greens = [i for i, (_, s) in enumerate(self.phases) if not is_yellow(s) and ("G" in s or "g" in s)]
        self.since, self.target, self.in_yellow_until = 0.0, None, None
        conn.trafficlight.setPhase(tid, self.greens[0])
        conn.trafficlight.setPhaseDuration(tid, 10_000)

    def pressure(self, k):
        state, seen, total = self.phases[k][1], set(), 0
        for i, lk in enumerate(self.links):
            if lk and state[i] in "Gg":
                a, b = lk[0][0], lk[0][1]
                if (a, b) in seen:
                    continue
                seen.add((a, b))
                total += self.conn.lane.getLastStepHaltingNumber(a) - self.conn.lane.getLastStepHaltingNumber(b)
        return total

    def step(self, now):
        tl = self.conn.trafficlight
        if self.in_yellow_until is not None:              # идёт переключение
            if now >= self.in_yellow_until:
                tl.setPhase(self.tid, self.target); tl.setPhaseDuration(self.tid, 10_000)
                self.in_yellow_until, self.since = None, now
            return
        cur = tl.getPhase(self.tid)
        if now - self.since < self.min_green:
            return
        p = {k: self.pressure(k) for k in self.greens}
        best = max(p, key=p.get)
        if (best != cur and p[best] > p.get(cur, -1e9)) or now - self.since >= self.max_green:
            if best == cur:   # max_green: берём следующую зелёную фазу
                best = self.greens[(self.greens.index(cur) + 1) % len(self.greens)] if cur in self.greens else self.greens[0]
            nxt = (cur + 1) % len(self.phases)
            self.target = best
            if is_yellow(self.phases[nxt][1]):
                tl.setPhase(self.tid, nxt); tl.setPhaseDuration(self.tid, 10_000)
                self.in_yellow_until = now + self.phases[nxt][0]
            else:
                tl.setPhase(self.tid, best); tl.setPhaseDuration(self.tid, 10_000); self.since = now


# ----------------------------------------------------------------------------
# Запуск симуляции
# ----------------------------------------------------------------------------
def run(net, corridor, demand, buses, stops_file, programs, controller="fixed", offsets=None, seed=1,
        end=4200, warmup=600, record_trajectories=None, label="run"):
    """Запускает симуляцию и возвращает метрики.
    controller: 'fixed' (программы как в файле programs), 'maxpressure'.
    offsets: словарь сдвигов {tls: секунды} для «зелёной волны» (только для fixed).
    record_trajectories: (t_from, t_to) — записать положения машин на Чуй для диаграммы «время—путь»."""
    trip = WORK / f"trip_{label}.xml"
    traci.start([str(BIN / "sumo"), "-n", NET, "-r", f"{demand},{buses}", "-a", f"{stops_file},{programs}",
                 "--seed", str(seed), "-e", str(end), "--time-to-teleport", "300",
                 "--tripinfo-output", str(trip), "--no-step-log", "true", "--no-warnings", "true"], label=label)
    conn = traci.getConnection(label)
    xj = dict(zip(corridor["tls"], corridor["x_м"]))
    if offsets:
        apply_offsets(conn, net, offsets)
    mps = [MaxPressure(conn, t) for t in corridor["tls"]] if controller == "maxpressure" else []
    last_x, crossings, queue, traj, signals = {}, [], [], [], []
    east_links = {t: chuy_links(net, t, "E") for t in corridor["tls"]}
    chuy_edges = {e.getID() for e in net.getEdges() if e.getName() in (CHUY, "Чуй проспект")}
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
                                crossings.append((v, v[3], tid, now))
                    last_x[v] = x
            if record_trajectories and record_trajectories[0] <= now <= record_trajectories[1]:
                for v in conn.vehicle.getIDList():
                    if conn.vehicle.getRoadID(v) in chuy_edges:
                        x, y = conn.vehicle.getPosition(v)
                        traj.append((now, v, x, conn.vehicle.getAngle(v), conn.vehicle.getSpeed(v)))
                for t in corridor["tls"]:
                    st = conn.trafficlight.getRedYellowGreenState(t)
                    signals.append((now, t, any(st[i] in "Gg" for i in east_links[t])))
            if now % 5 == 0 and now > warmup:
                queue.append(sum(conn.edge.getLastStepHaltingNumber(e) for e in conn.edge.getIDList() if not e.startswith(":")))
        not_entered = conn.simulation.getMinExpectedNumber() - conn.vehicle.getIDCount()
    finally:
        conn.close()

    trips = pd.DataFrame([t.attrib for t in ET.parse(trip).getroot().iter("tripinfo")])
    trip.unlink(missing_ok=True)
    for c in ["depart", "duration", "timeLoss", "departDelay"]:
        trips[c] = trips[c].astype(float)
    trips = trips[trips["depart"] > warmup]
    cars = trips[~trips["id"].str.startswith("bus")]
    through = cars[cars["id"].str.startswith("main_")]
    through = through[through["arrivalLane"].str.rsplit("_", n=1).str[0].isin(
        [main_route(net, "E")[-1], main_route(net, "W")[-1]])]

    cr = pd.DataFrame(crossings, columns=["bus", "dir", "tls", "t"])
    cr = cr.merge(corridor[["tls", "перекрёсток"]], on="tls")
    seg = []
    order = list(corridor["перекрёсток"])
    for (bus, d), g in cr.groupby(["bus", "dir"]):
        if g["t"].min() < warmup:
            continue
        g = g.sort_values("t")
        for (a, ta), (b, tb) in zip(g[["перекрёсток", "t"]].values[:-1], g[["перекрёсток", "t"]].values[1:]):
            if abs(order.index(a) - order.index(b)) == 1:
                seg.append((d, a, b, tb - ta))
    seg = pd.DataFrame(seg, columns=["dir", "from", "to", "time_s"])
    metrics = {"потери_машин_с": (cars["timeLoss"] + cars["departDelay"]).mean(),
               "транзит_по_Чуй_с": through["duration"].mean(),
               "транзит_на_восток_с": through[through["id"].str.startswith("main_E")]["duration"].mean(),
               "транзит_на_запад_с": through[through["id"].str.startswith("main_W")]["duration"].mean(),
               # время автобуса через весь коридор = сумма средних времён по отрезкам, среднее по двум направлениям
               "автобус_коридор_с": seg.groupby(["dir", "from", "to"])["time_s"].mean().groupby("dir").sum().mean(),
               "очередь_средняя": float(np.mean(queue)),
               "проехало_машин": len(cars), "не_въехали": not_entered}
    traj = pd.DataFrame(traj, columns=["t", "id", "x", "angle", "speed"])
    traj.attrs["signals"] = pd.DataFrame(signals, columns=["t", "tls", "зелёный_на_восток"])
    return metrics, seg, traj
