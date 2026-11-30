"""Сеть из двух параллельных улиц: пр. Чуй и ул. Киевская, от пр. Чынгыза Айтматова до ул. Ибраимова.
Используется ноутбуком 09_chuy_kiev_network.ipynb.

Главное отличие от коридора (этапы 6 и 8): у водителя есть выбор, ехать по Чуй или по Киевской.
Поэтому умный светофор на одной улице меняет поток на другой.
"""
import os, sys, re, math, json, subprocess
from pathlib import Path
import numpy as np
import pandas as pd
import xml.etree.ElementTree as ET
import sumo, sumolib, traci

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "../stage6"))
import corridor as c6                         # программы светофоров, сдвиги и Max-Pressure из этапа 6

os.environ["SUMO_HOME"] = sumo.SUMO_HOME
BIN = Path(sumo.SUMO_HOME) / "bin"
WORK = HERE / "sumo"
NET = str(WORK / "network2.net.xml")
BBOX = dict(south=42.8728, west=74.5865, north=42.8780, east=74.6195)
CHUY, KIEV = "Чүй проспекти", "Киев көчөсү"

# Въезды и выезды по главным улицам (рёбра на краях карты)
ENTRY = {"Чуй_E": None, "Чуй_W": None, "Киев_E": "375225032#0", "Киев_W": "-25506382#10"}
EXIT = {"Чуй_E": None, "Чуй_W": None, "Киев_E": "25506382#10", "Киев_W": "-375225032#1"}


# ----------------------------------------------------------------------------
# Сеть
# ----------------------------------------------------------------------------
def build_net():
    """1) обрезаем карту по прямоугольнику; 2) netconvert как на этапе 6;
    3) добавляем встречную автобусную полосу на Киевской (в OSM она есть как lanes:bus:backward=1,
       но netconvert её не создаёт) и пересобираем светофоры."""
    raw, clip = WORK / "network.osm.xml", WORK / "network_clip.osm.xml"
    tree = ET.parse(raw); root = tree.getroot(); b = BBOX
    inside = {n.get("id") for n in root.iter("node")
              if b["south"] <= float(n.get("lat")) <= b["north"] and b["west"] <= float(n.get("lon")) <= b["east"]}
    for w in list(root.findall("way")):
        refs, tags, runs, cur = [nd.get("ref") for nd in w.findall("nd")], w.findall("tag"), [], []
        for r in refs:
            if r in inside: cur.append(r)
            else:
                if len(cur) >= 2: runs.append(cur)
                cur = []
        if len(cur) >= 2: runs.append(cur)
        root.remove(w)
        for k, run_ in enumerate(runs):
            nw = ET.SubElement(root, "way", {"id": w.get("id") if k == 0 else f"{w.get('id')}{k:02d}"})
            for r in run_: ET.SubElement(nw, "nd", {"ref": r})
            for t in tags: nw.append(t)
    for n in list(root.findall("node")):
        if n.get("id") not in inside: root.remove(n)
    tree.write(clip, encoding="utf-8")
    types = ",".join(f"highway.{t}" for t in ["primary", "primary_link", "secondary", "secondary_link", "tertiary",
                                              "tertiary_link", "unclassified", "residential"])
    base = str(WORK / "network.net.xml")
    run_cmd([str(BIN / "netconvert"), "--osm-files", str(clip), "-o", base, "--keep-edges.by-type", types,
             "--remove-edges.isolated", "--geometry.remove", "--roundabouts.guess", "--ramps.guess", "--junctions.join",
             "--tls.guess-signals", "--tls.join", "--tls.discard-simple", "--tls.default-type", "static",
             "--output.street-names", "--output.original-names"])
    net0 = sumolib.net.readNet(base)
    lines = ['<edges>']
    for e in net0.getEdges():
        if e.getName() != KIEV or e.getShape()[-1][0] <= e.getShape()[0][0]:
            continue
        twin = [o for o in e.getToNode().getOutgoing() if o.getName() == KIEV and o.getToNode() == e.getFromNode()]
        if twin:
            continue
        shape = " ".join(f"{x:.2f},{y:.2f}" for x, y in reversed(e.getShape()))
        lines.append(f'    <edge id="bus_{e.getID()}" from="{e.getToNode().getID()}" to="{e.getFromNode().getID()}" '
                     f'numLanes="1" speed="{e.getSpeed():.2f}" allow="bus" name="{KIEV}" shape="{shape}"/>')
    lines.append('</edges>')
    (WORK / "kiev_buslane.edg.xml").write_text("\n".join(lines))
    first = max((e for e in net0.getEdges() if e.getName() == KIEV and e.getShape()[-1][0] > e.getShape()[0][0]
                 and not [o for o in e.getToNode().getOutgoing() if o.getName() == KIEV and o.getToNode() == e.getFromNode()]),
                key=lambda e: e.getShape()[-1][0])
    feeder = [i for i in first.getToNode().getIncoming() if i.getName() == KIEV and i.getShape()[-1][0] < i.getShape()[0][0]][0]
    (WORK / "kiev_buslane.con.xml").write_text(
        f'<connections>\n    <connection from="{feeder.getID()}" to="bus_{first.getID()}" fromLane="0" toLane="0"/>\n</connections>\n')
    run_cmd([str(BIN / "netconvert"), "--sumo-net-file", base, "--edge-files", str(WORK / "kiev_buslane.edg.xml"),
             "--connection-files", str(WORK / "kiev_buslane.con.xml"), "-o", NET, "--tls.rebuild"])
    return load_net()


def run_cmd(cmd):
    res = subprocess.run([str(c) for c in cmd], capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(res.stderr[-1500:])


def street_of_tls(net, tid):
    names = {c[0].getEdge().getName() for c in net.getTLS(tid).getConnections()}
    return "Чуй" if CHUY in names else "Киевская" if KIEV in names else "другая"


def load_net():
    """Сеть и таблица светофоров: улица, координата x, поперечная улица."""
    net = sumolib.net.readNet(NET, withPrograms=True)
    rows = []
    for t in net.getTrafficLights():
        pts = [c[0].getEdge().getToNode().getCoord() for c in t.getConnections()]
        x, y = np.mean(pts, axis=0)
        cross = sorted({c[0].getEdge().getName() for c in t.getConnections()} - {CHUY, KIEV, ""})
        rows.append({"tls": t.getID(), "улица": street_of_tls(net, t.getID()), "поперечная": ", ".join(cross),
                     "x_м": round(float(x), 1), "y_м": round(float(y), 1)})
    tls = pd.DataFrame(rows).sort_values(["улица", "x_м"]).reset_index(drop=True)
    for d in ("E", "W"):
        ENTRY[f"Чуй_{d}"] = main_edge(net, CHUY, d, entry=True)
        EXIT[f"Чуй_{d}"] = main_edge(net, CHUY, d, entry=False)
    return net, tls


def main_edge(net, name, direction, entry):
    """Крайнее ребро улицы: въезд (entry) или выезд, для направления E (на восток) или W."""
    es = [e for e in net.getEdges() if e.getName() == name and (e.getShape()[-1][0] > e.getShape()[0][0]) == (direction == "E")]
    sign = 1 if direction == "E" else -1
    if entry:
        return min(es, key=lambda e: sign * e.getShape()[0][0]).getID()
    return max(es, key=lambda e: sign * e.getShape()[-1][0]).getID()


def fringe_side_edges(net):
    """Въезды и выезды поперечных улиц на краях карты (север и юг)."""
    xmin, ymin, xmax, ymax = net.getBoundary()
    ins, outs = [], []
    for e in net.getEdges():
        if e.getName() in (CHUY, KIEV) or e.getID().startswith("bus_") or not e.allows("passenger"):
            continue
        (x0, y0), (x1, y1) = e.getShape()[0], e.getShape()[-1]
        if (y0 < ymin + 15 or y0 > ymax - 15) and not [i for i in e.getIncoming() if i.getFromNode() != e.getToNode()]:
            ins.append(e.getID())
        if (y1 < ymin + 15 or y1 > ymax - 15) and not [o for o in e.getOutgoing() if o.getToNode() != e.getFromNode()]:
            outs.append(e.getID())
    return ins, outs


# ----------------------------------------------------------------------------
# Спрос
# ----------------------------------------------------------------------------
def write_demand(net, q_chuy_E, q_chuy_W, q_kiev_E, q_side, end=4200, speed_factor=1.0, out=WORK / "demand.rou.xml"):
    """Потоки «откуда → куда». Путь каждой машины SUMO выбирает сам (кратчайший по времени),
    а с «навигатором» (rerouting) машина ещё и меняет путь по дороге, если впереди пробка.
        q_chuy_E, q_chuy_W — въезд на Чуй с запада / с востока;
        q_kiev_E — въезд на Киевскую с запада (Киевская здесь в основном односторонняя на восток);
        q_side — с каждой поперечной улицы, машин в час.
    Машины с запада едут на восточный край (половина к концу Чуй, половина к концу Киевской), и наоборот."""
    side_in, side_out = fringe_side_edges(net)
    flows = []
    east_ends, west_ends = [EXIT["Чуй_E"], EXIT["Киев_E"]], [EXIT["Чуй_W"], EXIT["Киев_W"]]
    for fid, src, q, ends in (("chuyE", ENTRY["Чуй_E"], q_chuy_E, east_ends), ("kievE", ENTRY["Киев_E"], q_kiev_E, east_ends),
                              ("chuyW", ENTRY["Чуй_W"], q_chuy_W, west_ends)):
        for k, dst in enumerate(ends):
            flows.append((f"{fid}_{k}", src, dst, q / len(ends)))
    for i, src in enumerate(side_in):
        dests = east_ends + west_ends + side_out[:0]
        for k, dst in enumerate(dests):
            flows.append((f"side{i}_{k}", src, dst, q_side / len(dests)))
    lines = ['<routes>', f'    <vType id="car" vClass="passenger" sigma="0.5" speedFactor="{speed_factor:.2f}"/>']
    for fid, a, b, q in flows:
        if q >= 1 and a != b:
            lines.append(f'    <flow id="{fid}" type="car" from="{a}" to="{b}" begin="0" end="{end}" vehsPerHour="{q:.1f}" '
                         f'departLane="best" departSpeed="max"/>')
    lines.append('</routes>')
    Path(out).write_text("\n".join(lines))
    return out


def bus_routes(net):
    """Автобусные маршруты строго по своей улице: по Киевской на восток и на запад (по встречной автобусной
    полосе), по Чуй в обе стороны. Идём от въезда по рёбрам с тем же названием, не разворачиваясь."""
    def along(start, stop):
        path = [net.getEdge(start)]
        while path[-1].getID() != stop:
            nxt = [o for o in path[-1].getOutgoing() if o.getName() == path[0].getName() and o.allows("bus")
                   and o.getToNode() != path[-1].getFromNode() and o not in path]
            if not nxt:
                break
            path.append(nxt[0])
        return [e.getID() for e in path]
    return {"Киевская_E": along(ENTRY["Киев_E"], EXIT["Киев_E"]), "Киевская_W": along(ENTRY["Киев_W"], EXIT["Киев_W"]),
            "Чуй_E": along(ENTRY["Чуй_E"], EXIT["Чуй_E"]), "Чуй_W": along(ENTRY["Чуй_W"], EXIT["Чуй_W"])}


def write_stops(net, stops_df, routes, out=WORK / "bus_stops.add.xml"):
    """Остановки из датасета: на ближайшем ребре автобусного маршрута, на крайней правой полосе для автобусов."""
    used = {e for r in routes.values() for e in r}
    xml, on_edge = [], {}
    xmax, ymax = net.getBoundary()[2], net.getBoundary()[3]
    for _, s in stops_df.iterrows():
        x, y = net.convertLonLat2XY(s["lng"], s["lat"])
        if not (0 <= x <= xmax and 0 <= y <= ymax):
            continue
        near = [(l, d) for l, d in net.getNeighboringLanes(x, y, 25) if l.getEdge().getID() in used]
        if not near:
            continue
        edge = min(near, key=lambda t: t[1])[0].getEdge()
        lane = [l for l in edge.getLanes() if l.allows("bus")][0]
        if edge.getID() in on_edge or lane.getLength() < 30:
            continue
        pos, _ = lane.getClosestLanePosAndDist((x, y))
        a = max(1, min(pos - 10, lane.getLength() - 23))
        sid = f"stop_{s['id']}"
        xml.append(f'    <busStop id="{sid}" lane="{lane.getID()}" startPos="{a:.1f}" endPos="{a + 20:.1f}" name="{s["name_ru"]}"/>')
        on_edge[edge.getID()] = sid
    Path(out).write_text("<additional>\n" + "\n".join(xml) + "\n</additional>\n")
    return on_edge


def write_buses(routes, stops_on_edge, per_hour=20, dwell=30, end=4200, speed_factor=1.0, out=WORK / "buses.rou.xml"):
    lines = ['<routes>', f'    <vType id="bus" vClass="bus" length="12" sigma="0.3" color="1,0.8,0" speedFactor="{speed_factor:.2f}"/>']
    for key, r in routes.items():
        stops = "".join(f'<stop busStop="{stops_on_edge[e]}" duration="{dwell}"/>' for e in r if e in stops_on_edge)
        lines.append(f'    <route id="r_{key}" edges="{" ".join(r)}"/>')
        lines.append(f'    <flow id="bus{key}" type="bus" route="r_{key}" begin="0" end="{end}" period="{3600 / per_hour:.1f}" '
                     f'departLane="best">{stops}</flow>')
    lines.append('</routes>')
    Path(out).write_text("\n".join(lines))
    return out


# ----------------------------------------------------------------------------
# Запуск
# ----------------------------------------------------------------------------
def probe_edges(net, x=1300):
    """Рёбра на восток посередине участка: по ним считаем, сколько машин выбрали Чуй, а сколько Киевскую."""
    out = {}
    for name, key in ((CHUY, "Чуй"), (KIEV, "Киевская")):
        es = [e for e in net.getEdges() if e.getName() == name and e.allows("passenger")
              and e.getShape()[-1][0] > e.getShape()[0][0] and e.getShape()[0][0] <= x <= e.getShape()[-1][0]]
        out[key] = es[0].getID() if es else None
    return out


def run(net, tls, demand, buses, stops_file, programs, controller="fixed", rerouting=0.0, seed=1, end=4200,
        warmup=600, label="run", junction_x=None, offsets=None):
    """controller: 'fixed' (программы из файла) или 'maxpressure' (на всех светофорах).
    rerouting: доля машин с «навигатором», который каждые 60 с пересчитывает путь по текущим пробкам.
    junction_x: {(улица): [x перекрёстков]} — где засекать автобусы, чтобы считать время по отрезкам."""
    trip = WORK / f"trip_{label}.xml"
    args = [str(BIN / "sumo"), "-n", NET, "-r", f"{demand},{buses}", "-a", f"{stops_file},{programs}", "--seed", str(seed),
            "-e", str(end), "--time-to-teleport", "300", "--tripinfo-output", str(trip), "--no-step-log", "true",
            "--no-warnings", "true"]
    if rerouting:
        args += ["--device.rerouting.probability", str(rerouting), "--device.rerouting.period", "60",
                 "--device.rerouting.adaptation-steps", "18"]
    traci.start(args, label=label)
    conn = traci.getConnection(label)
    if offsets:
        c6.apply_offsets(conn, net, offsets)
    mps = [c6.MaxPressure(conn, t) for t in tls["tls"]] if controller == "maxpressure" else []
    last_x, cross = {}, []
    probes = probe_edges(net)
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
                    key = v[3:].split(".")[0]               # например «Киевская_E»
                    x = conn.vehicle.getPosition(v)[0]
                    if v in last_x:
                        for i, xx in enumerate(junction_x[key.split("_")[0]]):
                            if (last_x[v] - xx) * (x - xx) < 0:
                                cross.append((v, key, i, now))
                    last_x[v] = x
        not_entered = conn.simulation.getMinExpectedNumber() - conn.vehicle.getIDCount()
    finally:
        conn.close()
    trips = pd.DataFrame([t.attrib for t in ET.parse(trip).getroot().iter("tripinfo")])
    trip.unlink(missing_ok=True)
    for c in ["depart", "duration", "timeLoss", "departDelay", "rerouteNo"] if "rerouteNo" in trips else ["depart", "duration", "timeLoss", "departDelay"]:
        trips[c] = trips[c].astype(float)
    trips = trips[trips["depart"] > warmup]
    cars = trips[~trips["id"].str.startswith("bus")]
    through = cars[cars["id"].str.match(r"^(chuyE|kievE|chuyW)_")]
    seg = []
    cr = pd.DataFrame(cross, columns=["bus", "route", "j", "t"])
    for (bus, key), g in cr.groupby(["bus", "route"]):
        if g["t"].min() < warmup:
            continue
        g = g.sort_values("t")
        for (a, ta), (b, tb) in zip(g[["j", "t"]].values[:-1], g[["j", "t"]].values[1:]):
            if abs(a - b) == 1:
                seg.append((key, int(a), int(b), tb - ta))
    seg = pd.DataFrame(seg, columns=["route", "from", "to", "time_s"])
    metrics = {"потери_машин_с": (cars["timeLoss"] + cars["departDelay"]).mean(),
               "транзит_с": through["duration"].mean(),
               "проехало_машин": len(cars), "не_въехали": not_entered,
               "доля_на_Киевской": len(seen["Киевская"]) / max(1, len(seen["Киевская"]) + len(seen["Чуй"]))}
    return metrics, seg, cars
