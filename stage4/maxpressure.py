"""Контроллер Max-Pressure (та же логика, что в 04_controllers.ipynb), чтобы запускать его из скриптов."""
import json
import xml.etree.ElementTree as ET
import sumolib, traci

YELLOW, MIN_GREEN, MAX_GREEN = 4, 15, 90
NET = "../stage2/sumo/area.net.xml"
TLS_ID = json.load(open("../stage2/output/network_info.json"))["tls_id"]


def approach_edges(routes_file="sumo/peak.rou.xml"):

    net = sumolib.net.readNet(NET, withPrograms=True)
    in_edges = {c[0].getEdge().getID() for c in net.getTLS(TLS_ID).getConnections()}
    routes = {r.get("id")[2:]: r.get("edges").split() for r in ET.parse(routes_file).getroot().iter("route")}
    def upto(move):
        r = routes[move]
        return r[:max(i for i, e in enumerate(r) if e in in_edges) + 1]
    return {"В": upto("В→З"), "З": upto("З→В"), "С": upto("С→З")}


class MaxPressure:
    """Вызывайте step(now) каждую секунду симуляции. conn — соединение traci (или сам модуль traci)."""
    def __init__(self, approach, conn=traci):
        self.approach, self.conn, self.since = approach, conn, 0.0

    def step(self, now):
        tl = self.conn.trafficlight
        phase = tl.getPhase(TLS_ID)
        tl.setPhaseDuration(TLS_ID, 1000)
        if phase in (1, 3):
            if now - self.since >= YELLOW:
                tl.setPhase(TLS_ID, (phase + 1) % 4); tl.setPhaseDuration(TLS_ID, 1000); self.since = now
            return
        if now - self.since < MIN_GREEN:
            return
        q = {a: sum(self.conn.edge.getLastStepHaltingNumber(e) for e in es) for a, es in self.approach.items()}
        pressure = {0: q["В"] + q["З"], 2: q["С"]}
        other = 2 if phase == 0 else 0
        if pressure[other] > pressure[phase] or now - self.since >= MAX_GREEN:
            tl.setPhase(TLS_ID, phase + 1); tl.setPhaseDuration(TLS_ID, 1000); self.since = now
