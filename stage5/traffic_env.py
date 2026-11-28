"""Наш перекрёсток пр. Чуй × ул. Лермонтова в виде среды Gymnasium для обучения с подкреплением.

Как это работает в двух словах:
    * внутри крутится настоящая симуляция SUMO (сеть из этапа 2, потоки машин и автобусов из этапа 3);
    * агент раз в 5 секунд смотрит на перекрёсток (состояние) и решает:
      0 = оставить текущий зелёный, 1 = переключить на другую улицу (действие);
    * после каждого решения агент получает награду: минус число стоящих на подъездах машин.

Gymnasium это стандарт «разъёма» для RL: любая среда должна уметь reset() (начать эпизод заново)
и step(action) (сделать ход). Благодаря этому библиотека Stable-Baselines3 может обучать агента
на нашем перекрёстке, ничего не зная про SUMO.
"""
import os, re, json, uuid
from pathlib import Path
import numpy as np
import gymnasium as gym
from gymnasium import spaces
import xml.etree.ElementTree as ET
import sumo, sumolib, traci

# --- Пути к файлам из предыдущих этапов ---
os.environ["SUMO_HOME"] = sumo.SUMO_HOME                     # SUMO ищет свои файлы по этой переменной
SUMO_BIN = Path(sumo.SUMO_HOME) / "bin" / "sumo"              # симулятор без окна (так быстрее)
HERE = Path(__file__).resolve().parent                        # папка stage5, где лежит этот файл
NET = str(HERE / "../stage2/sumo/area.net.xml")               # дорожная сеть (этап 2)
STOPS = str(HERE / "../stage3/sumo/bus_stops.add.xml")        # автобусные остановки (этап 3)
TLS_FILE = str(HERE / "../stage4/sumo/tl_fixed_90_peak.add.xml")  # стартовая программа 90 с, дальше управляет агент
TLS_ID = json.load(open(HERE / "../stage2/output/network_info.json"))["tls_id"]   # id нашего светофора в SUMO

# --- Правила безопасности (одинаковые для всех алгоритмов на этапах 4 и 5) ---
YELLOW = 4        # жёлтый между фазами, секунд
MIN_GREEN = 15    # зелёный не короче 15 с (чтобы пешеходы успели перейти)
MAX_GREEN = 90    # и не длиннее 90 с (чтобы другая улица не ждала вечно)

# Фазы программы светофора (как на этапах 3–4):
#   0 = зелёный Чуй, 1 = жёлтый после Чуй, 2 = зелёный Лермонтова, 3 = жёлтый после Лермонтова.


def make_routes(scale, path):
    """Делаем файл с потоками машин «пик × scale».

    Берём потоки часа пик из этапа 3 и умножаем число легковых машин в час (vehsPerHour)
    на scale. Например, scale = 1.2 значит «+20% машин». Автобусы не трогаем
    (у них задан интервал period, а не vehsPerHour).
    """
    text = (HERE / "../stage3/sumo/peak.rou.xml").read_text()
    # re.sub находит каждое vehsPerHour="число" и заменяет число на число × scale
    text = re.sub(r'vehsPerHour="(\d+)"', lambda m: f'vehsPerHour="{float(m.group(1)) * scale:.0f}"', text)
    Path(path).write_text(text)


def approach_edges():
    """Для каждого подъезда (В, З, С) находим список рёбер дороги до стоп-линии.

    Очередь в час пик бывает длиннее последнего куска дороги перед светофором,
    поэтому считаем стоящие машины на всём подъезде, а не только у стоп-линии.
    Возвращает словарь вида {"В": [ребро1, ребро2, ...], "З": [...], "С": [...]}.
    """
    net = sumolib.net.readNet(NET, withPrograms=True)
    # рёбра, которые входят прямо в наш светофор (последние куски перед стоп-линией)
    in_edges = {c[0].getEdge().getID() for c in net.getTLS(TLS_ID).getConnections()}
    # маршруты из этапа 3: «В→З» → список рёбер от края карты до края карты
    routes = {r.get("id")[2:]: r.get("edges").split()
              for r in ET.parse(HERE / "../stage3/sumo/peak.rou.xml").getroot().iter("route")}

    def upto(move):
        """Отрезаем маршрут по стоп-линию: оставляем рёбра от края карты до светофора включительно."""
        r = routes[move]
        return r[:max(i for i, e in enumerate(r) if e in in_edges) + 1]

    # Для каждого подъезда берём любой маршрут, который с него начинается
    return {"В": upto("В→З"), "З": upto("З→В"), "С": upto("С→З")}


class TrafficLightEnv(gym.Env):
    """Перекрёсток как «игра» для RL-агента.

    Состояние (8 чисел, все примерно от 0 до 1, так нейросети учатся лучше):
        [0..2] сколько машин СТОИТ на подъездах В, З, С (делим на 30);
        [3..5] сколько машин ЕДЕТ к перекрёстку на подъездах В, З, С (делим на 30),
               это «очередь из будущего»;
        [6]    сколько секунд уже горит текущий зелёный (делим на MAX_GREEN = 90);
        [7]    какая фаза горит: 0 = Чуй, 1 = Лермонтова.
    Действие: 0 = оставить зелёный, 1 = переключить.
    Награда: −(всего стоит машин на подъездах) / 30, после каждого шага.
    Эпизод: warmup_s секунд разогрева по обычной программе, потом episode_s секунд управляет агент.
    """
    metadata = {"render_modes": []}          # окна у среды нет (смотрим через GIF или sumo-gui)

    def __init__(self, scales=(0.9, 1.0, 1.1, 1.2), episode_s=1800, warmup_s=300, decision_s=5, seed=0):
        """
        scales      — из каких загрузок случайно выбирать поток в каждом эпизоде (× час пик);
        episode_s   — сколько секунд управляет агент в одном эпизоде (1800 = 30 минут);
        warmup_s    — сколько секунд «разогрева» перед эпизодом, пока сеть наполняется машинами;
        decision_s  — как часто агент принимает решение (раз в 5 секунд);
        seed        — зерно случайности для выбора загрузки и seed SUMO в каждом эпизоде.
        """
        super().__init__()
        self.scales, self.episode_s, self.warmup_s, self.decision_s = scales, episode_s, warmup_s, decision_s
        # Описание «формы» состояния и действий для RL-библиотеки:
        self.observation_space = spaces.Box(0.0, 10.0, shape=(8,), dtype=np.float32)   # 8 дробных чисел
        self.action_space = spaces.Discrete(2)                                           # действие 0 или 1
        self.approach = approach_edges()                    # рёбра каждого подъезда (см. функцию выше)
        self.rng = np.random.default_rng(seed)              # свой генератор случайных чисел
        # Уникальное имя соединения с SUMO: можно запускать несколько сред одновременно
        self.label = f"env-{uuid.uuid4().hex[:8]}"
        self.conn = None                                    # соединение TraCI с симуляцией (появится в reset)
        self.on_second = None          # необязательная функция, которую вызываем каждую секунду (для замеров)
        self.route_file = str(HERE / "sumo" / f"{self.label}.rou.xml")   # сюда пишем потоки этого эпизода

    # ------------------------------------------------------------------
    # Вспомогательные методы (с «_» в начале: их вызывает сама среда, не агент)
    # ------------------------------------------------------------------
    def _counts(self):
        """Считаем машины на каждом подъезде.
        halt  — сколько стоит (скорость меньше 0,1 м/с),
        total — сколько всего (стоят + едут)."""
        halt = {a: sum(self.conn.edge.getLastStepHaltingNumber(e) for e in es) for a, es in self.approach.items()}
        total = {a: sum(self.conn.edge.getLastStepVehicleNumber(e) for e in es) for a, es in self.approach.items()}
        return halt, total

    def _obs(self):
        """Собираем состояние: те самые 8 чисел, которые видит агент."""
        halt, total = self._counts()
        green = 0 if self.phase == 0 else 1                            # 0 = Чуй, 1 = Лермонтова
        moving = [max(0, total[a] - halt[a]) / 30 for a in "ВЗС"]      # едущие = все − стоящие
        return np.array([halt[a] / 30 for a in "ВЗС"] + moving +
                        [min(self.green_time, MAX_GREEN) / MAX_GREEN, green], dtype=np.float32)

    def _sim(self, seconds):
        """Прокручиваем симуляцию на заданное число секунд (1 шаг SUMO = 1 секунда)."""
        for _ in range(int(seconds)):
            self.conn.simulationStep()
            if self.on_second:                  # если кто-то попросил делать замеры каждую секунду,
                self.on_second(self.conn)       # вызываем его функцию (так считаем время автобусов на экзамене)

    def _switch(self):
        """Переключение: жёлтый 4 с, потом зелёный другой улице."""
        # Включаем жёлтую фазу (она идёт сразу за текущей зелёной: 0 → 1 или 2 → 3).
        self.conn.trafficlight.setPhase(TLS_ID, self.phase + 1)
        # setPhaseDuration(1000) значит «держи эту фазу очень долго»: так SUMO не переключит её сам,
        # фазами управляем только мы.
        self.conn.trafficlight.setPhaseDuration(TLS_ID, 1000)
        self._sim(YELLOW)                                   # 4 секунды жёлтого
        self.phase = 2 if self.phase == 0 else 0            # зелёный другой улице
        self.conn.trafficlight.setPhase(TLS_ID, self.phase)
        self.conn.trafficlight.setPhaseDuration(TLS_ID, 1000)
        self.green_time = 0                                 # отсчёт зелёного начинается заново
        return YELLOW

    # ------------------------------------------------------------------
    # Интерфейс Gymnasium: эти два метода вызывает RL-библиотека
    # ------------------------------------------------------------------
    def reset(self, seed=None, options=None):
        """Начинаем новый эпизод. Возвращает (первое состояние, словарь с доп. информацией).

        options (необязательно) позволяет задать эпизод вручную, например на экзамене:
            {"scale": 1.2, "sim_seed": 101, "extra_args": [доп. настройки SUMO]}
        Иначе загрузка и seed выбираются случайно.
        """
        super().reset(seed=seed)
        if self.conn is not None:                 # если предыдущая симуляция ещё открыта, закрываем
            self.conn.close()
        options = options or {}
        # Случайная загрузка из scales: агент учится на разных ситуациях, а не на одной
        scale = options.get("scale", float(self.rng.choice(self.scales)))
        # Случайный seed SUMO: машины каждый раз появляются немного по-разному
        sim_seed = options.get("sim_seed", int(self.rng.integers(1_000_000)))
        make_routes(scale, self.route_file)
        # Запускаем SUMO и подключаемся к нему через TraCI
        traci.start([str(SUMO_BIN), "-n", NET, "-r", self.route_file, "-a", f"{STOPS},{TLS_FILE}",
                     "--seed", str(sim_seed),
                     "--time-to-teleport", "300",            # машину, застрявшую на 5 мин, SUMO убирает
                     "--no-step-log", "true", "--no-warnings", "true"] + options.get("extra_args", []),
                    label=self.label)
        self.conn = traci.getConnection(self.label)
        # Разогрев: пока работает обычная программа 90 с, сеть наполняется машинами
        self._sim(self.warmup_s)
        self.green_time = 0
        # Берём управление: если сейчас горит Чуй (или жёлтый после неё), продолжаем с Чуй, иначе с Лермонтова
        self.phase = 0 if self.conn.trafficlight.getPhase(TLS_ID) in (0, 1) else 2
        self.conn.trafficlight.setPhase(TLS_ID, self.phase)
        self.conn.trafficlight.setPhaseDuration(TLS_ID, 1000)
        self.t0 = self.conn.simulation.getTime()          # момент начала эпизода (после разогрева)
        return self._obs(), {}

    def step(self, action):
        """Один ход агента: применяем действие и прокручиваем 5 секунд.

        Возвращает 5 вещей (так требует Gymnasium):
            новое состояние, награду, закончился ли эпизод, «обрезан» ли он (у нас всегда False),
            и словарь с доп. информацией (для графиков, агент его не видит).
        """
        # Переключаем, если агент попросил И зелёный уже горит ≥ 15 с,
        # или принудительно, если зелёный горит уже 90 с. Иначе просьба «переключить» игнорируется.
        want_switch = (action == 1 and self.green_time >= MIN_GREEN) or self.green_time >= MAX_GREEN
        if want_switch:
            self._switch()                       # 4 с жёлтого, потом зелёный другой улице
        self._sim(self.decision_s)               # 5 секунд живёт перекрёсток
        self.green_time += self.decision_s
        halt, _ = self._counts()
        reward = -sum(halt.values()) / 30        # награда: минус стоящие машины (делим на 30 для масштаба)
        # Эпизод заканчивается, когда агент управлял episode_s секунд
        done = self.conn.simulation.getTime() - self.t0 >= self.episode_s
        return self._obs(), reward, done, False, {"halting": sum(halt.values()), "switched": want_switch}

    def close(self):
        """Закрываем симуляцию и удаляем временный файл с потоками."""
        if self.conn is not None:
            self.conn.close()
            self.conn = None
        Path(self.route_file).unlink(missing_ok=True)
