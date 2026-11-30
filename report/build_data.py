"""Собирает данные всех этапов в report/data.json для страницы отчёта.
Запуск из корня проекта: uv run python report/build_data.py"""
import json, sys
from pathlib import Path
import numpy as np, pandas as pd

R = Path(__file__).resolve().parent
ROOT = R.parent
D = {}

# Этап 1: рейтинг перекрёстков и карта
rating = pd.read_csv(ROOT / "stage1/output/intersection_rating.csv")
sel = json.load(open(ROOT / "stage1/output/selected_intersection.json"))
D["junctions"] = rating[["junction", "lat", "lng", "delay_min_day", "delay_mean_s", "passes_day", "n_routes", "stop_dist_m"]] \
    .round({"lat": 5, "lng": 5, "delay_min_day": 1, "delay_mean_s": 1, "passes_day": 1, "stop_dist_m": 0}).to_dict(orient="records")
D["selected"] = {k: sel[k] for k in ["lat", "lng", "streets", "routes", "passes_per_day", "delay_min_per_day", "delay_mean_s",
                                     "peak_hours_weekday"]}
from datasets import load_dataset
shapes = load_dataset("aiacademy-kg/bishkek-transport", "telematics_route_shapes", split="train").to_pandas()
shapes = shapes[shapes["variant"] == "matched"].sort_values(["route", "direction", "seq"])
lines = []
for (route, d), g in shapes.groupby(["route", "direction"]):
    if d != shapes[shapes["route"] == route]["direction"].min():
        continue
    pts = g[["lat", "lng"]].values[::4].round(5).tolist()
    lines.append({"route": int(route), "pts": pts})
D["routes"] = lines
hourly = pd.read_csv(ROOT / "stage1/output/selected_hourly_delay.csv")
D["hourly"] = {dt: g.set_index("hour")["delay_mean_s"].round(1).to_dict() for dt, g in hourly.groupby("day_type")}
D["moves_real"] = pd.read_csv(ROOT / "stage1/output/selected_moves.csv").round(1).to_dict(orient="records")

# Этап 3: калибровка
cal = json.load(open(ROOT / "stage3/output/calibration.json"))
D["calibration"] = {k: cal[k] for k in ["targets_peak_s", "model_peak_s", "targets_offpeak_s", "model_offpeak_s",
                                        "peak_rmse_s", "offpeak_rmse_s", "flows_peak_veh_h", "tls_fixed_peak",
                                        "tls_fixed_offpeak", "offpeak_scale"]}

# Этап 4
s4 = pd.read_csv(ROOT / "stage4/output/comparison_summary.csv").rename(columns={"Unnamed: 0": "scenario", "Unnamed: 1": "controller"})
D["stage4"] = s4.round(1).to_dict(orient="records")

# Этап 5
D["rl_curve"] = (-pd.read_csv(ROOT / "stage5/output/training_curve.csv")["награда"] * 30 / 360).round(2).tolist()
D["stage5"] = pd.read_csv(ROOT / "stage5/output/exam_summary.csv").round(1).to_dict(orient="records")

# Этап 6
D["stage6"] = pd.read_csv(ROOT / "stage6/output/corridor_summary.csv").round(1).to_dict(orient="records")
c6 = json.load(open(ROOT / "stage6/output/corridor.json"))
D["corridor_cal"] = c6

# Этап 7 (пешеходы), если уже посчитан
p7 = ROOT / "stage7/output/pedestrian_summary.csv"
if p7.exists():
    D["stage7"] = pd.read_csv(p7).round(1).to_dict(orient="records")
    D["stage7_fit"] = pd.read_csv(ROOT / "stage7/output/pedestrian_fit.csv").round(1).to_dict(orient="records")
    D["stage7_moves"] = pd.read_csv(ROOT / "stage7/output/bus_delay_by_ped_level.csv", index_col=0).round(1).to_dict()

p8 = ROOT / "stage8/output/corridor_ped_summary.csv"
if p8.exists():
    D["stage8"] = pd.read_csv(p8).round(1).to_dict(orient="records")

p8m = ROOT / "stage8/output/corridor_mixed_summary.csv"
if p8m.exists():
    D["stage8_mix"] = pd.read_csv(p8m).round(1).to_dict(orient="records")

p9 = ROOT / "stage9/output/network_summary.csv"
if p9.exists():
    D["stage9"] = pd.read_csv(p9).round(3).to_dict(orient="records")

p9p = ROOT / "stage9/output/network_ped_summary.csv"
if p9p.exists():
    D["stage9_ped"] = pd.read_csv(p9p).round(2).to_dict(orient="records")

p9m = ROOT / "stage9/output/network_mix_summary.csv"
if p9m.exists():
    D["stage9_mix"] = pd.read_csv(p9m).round(1).to_dict(orient="records")

p9b = ROOT / "stage9/output/bus_priority_summary.csv"
if p9b.exists():
    D["stage9_bus"] = pd.read_csv(p9b).round(1).to_dict(orient="records")

def clean(o):
    """NaN → null: в JSON для браузера NaN недопустим."""
    if isinstance(o, dict): return {str(k): clean(v) for k, v in o.items()}
    if isinstance(o, list): return [clean(v) for v in o]
    if isinstance(o, float) and o != o: return None
    return o

json.dump(clean(D), open(R / "data.json", "w"), ensure_ascii=False, separators=(",", ":"), allow_nan=False)
print("data.json:", round((R / "data.json").stat().st_size / 1024), "КБ", list(D))
