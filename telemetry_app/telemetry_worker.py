"""Entrada de telemetria: adaptadores (serial, UDP, simulacion), parser y QThread.

Para conectar otra fuente: hacer una clase con open(), read_lines() y close() y
agregarla en make_adapter(). Para otro formato: agregar un caso en Parser.parse().
"""
import json
import math
import random
import re
import socket
import threading
import time
from collections import deque

from PySide6.QtCore import QThread, Signal

import route

MARKER_ID = 4                 # LocalPositioning.c
CAM_ANGLE_OFFSET_DEG = 0.0    # waypoints.h
TONE_HZ = {1: 900.0, 2: 1200.0}

# nombre que imprime zumo_mision -> texto del indicador
PHASES = {"WAIT": "IDLE", "GO": "FOLLOWING_WAYPOINT", "WORK": "FOLLOWING_WAYPOINT",
          "RETURN": "FOLLOWING_WAYPOINT", "ALIGN": "ALIGNING", "SETTLE": "SETTLING"}
IRR_NAMES = {1: "lightest", 2: "light", 3: "dark", 4: "darkest"}


# ---------------------------------------------------------------- adaptadores

class Adapter:
    """Entrega lineas de texto. read_lines() espera maximo ~0.1 s."""
    name = "?"

    def open(self):
        pass

    def read_lines(self):
        return []

    def close(self):
        pass


class SerialAdapter(Adapter):
    def __init__(self, port, baud=115200):
        self.port, self.baud, self.ser, self.buf = port, baud, None, b""
        self.name = f"Serial {port}"

    def open(self):
        import serial
        self.buf = b""
        # la Pico solo manda por USB cuando el DTR esta activo, pyserial lo activa
        self.ser = serial.Serial(self.port, self.baud, timeout=0.1)

    def read_lines(self):
        self.buf += self.ser.read(max(1, self.ser.in_waiting))
        *lines, self.buf = self.buf.split(b"\n")
        if len(self.buf) > 8192:          # basura sin saltos de linea
            lines.append(self.buf)
            self.buf = b""
        return [ln.decode("utf-8", "replace") for ln in lines]

    def close(self):
        if self.ser:
            self.ser.close()


class UdpAdapter(Adapter):
    def __init__(self, port=5000, host="0.0.0.0"):
        self.addr, self.sock = (host, port), None
        self.name = f"UDP port {port}"

    def open(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(self.addr)
        self.sock.settimeout(0.1)

    def read_lines(self):
        try:
            data, _ = self.sock.recvfrom(65535)
        except socket.timeout:
            return []
        return data.decode("utf-8", "replace").splitlines()

    def close(self):
        if self.sock:
            self.sock.close()


class SimAdapter(Adapter):
    """Robot simulado a 50 Hz: granero A -> P14 -> vuelta -> granero A, y repite.

    Manda los mismos paquetes JSON del README, con algunos perdidos y corruptos
    a proposito para ver los contadores.
    """
    name = "Simulation"
    DT = 0.02

    def __init__(self, realtime=True, faults=True):
        self.realtime, self.faults = realtime, faults

    def open(self):
        self.rnd = random.Random(4)
        self.wps = route.load_waypoints()
        self.x, self.y = route.BARN_A
        self.th = -math.pi / 2
        self.t = 0.0
        self.seq = 0
        self.v = self.w = self.e = 0.0
        self.out = []
        self.field = "A"
        self.irrigation = route.IrrigationMap()
        self.gray = route.gray_route()
        self.to_barn_b = False
        self._phase("WAIT", [])
        self.next = time.monotonic()

    def _phase(self, name, segs):
        self.phase, self.segs, self.i, self.t_phase = name, segs, 0, self.t
        self.toned = False
        self.out.append(f"PHASE {name} (field {self.field})")

    def _line_to(self, x, y):
        return [route.Segment(self.x, self.y, x, y)]

    def _via(self, *points):
        return route.build_path([(self.x, self.y, 0.0)] + [(x, y, 0.0) for x, y in points])

    def _tone(self):
        self.out.append("TONE field %s received (mag=%.1f, snr=%.0f dB)"
                        % (self.field, self.rnd.uniform(40, 90), self.rnd.uniform(12, 24)))

    def _follow(self):
        """Un paso del control de route.c. Devuelve True al terminar la ruta."""
        while True:
            s = self.segs[self.i]
            along, lat, th_path = s.project(self.x, self.y)
            if s.length - along > route.CAMBIO_MM:
                break
            self.i += 1
            if self.i == len(self.segs):
                return True
        self.e = lat
        err = route.wrap_pi(th_path - math.atan(0.012 * lat) - self.th)
        if abs(err) > math.radians(60):
            self.v, self.w = 0.0, max(-3.0, min(3.0, 5 * err))
            return False
        target = 240.0
        if s.kappa == 0:
            target = min(400.0, math.sqrt(200.0 ** 2 + 2 * 500 * max(0.0, s.length - along)))
        self.v = min(self.v + 700 * self.DT, target)
        self.w = max(-6.0, min(6.0, self.v * s.kappa + 5 * err))
        return False

    def _step(self):
        self.t += self.DT
        dt_phase = self.t - self.t_phase
        self.e = 0.0
        if self.phase == "WAIT":
            self.v = self.w = 0.0
            if dt_phase > 2.0:
                self._tone()
                start = self.wps[0][1:3] if self.field == "A" else self.gray[0][:2]
                self._phase("GO", self._line_to(*start))
        elif self.phase == "GO":
            if self._follow():
                self.v = 0.0
                if self.field == "A":
                    self._phase("ALIGN", [])
                else:
                    self._phase("WORK", route.build_path(self.gray))
        elif self.phase == "ALIGN":
            err = route.wrap_pi(math.pi / 2 - self.th)
            self.v, self.w = 0.0, max(-2.5, min(2.5, 3 * err))
            if abs(err) < 0.04:
                self._phase("WORK", route.build_lap(self.wps))
        elif self.phase == "WORK":
            if self.field == "A" and dt_phase > 8 and not self.toned:   # tono a media mision, se ignora
                self.toned = True
                self.out += ["TONE CAN TX OK field=2 seq=7 mag=31.5 snr=9 dB",
                             "Tone ignored, mission in progress"]
            if self._follow():
                self.v = self.w = 0.0
                if self.field == "A":
                    self._phase("SETTLE", [])
                else:
                    self._phase("RETURN", self._line_to(*route.BARN_B))
        elif self.phase == "SETTLE":
            self.v = self.w = 0.0
            if dt_phase > 0.5:
                self._phase("RETURN", self._line_to(*route.BARN_A))
        elif self.phase == "RETURN":
            if self._follow():
                self.v = self.w = 0.0
                self.out.append("BACK IN BARN, total time=%.2f s" % self.t)
                if self.field == "A" and not self.to_barn_b:
                    # igual que el firmware: del granero A se va solo al granero B
                    self.field, self.to_barn_b = "B", True
                    self._phase("RETURN", self._via(route.PASS_L, route.PASS_R, route.BARN_B))
                elif self.to_barn_b:
                    self.to_barn_b = False
                    self._phase("WAIT", [])
                else:                       # fin del campo B, vuelve a empezar en el granero A
                    self.field = "A"
                    self.x, self.y = route.BARN_A
                    self.th = -math.pi / 2
                    self._phase("WAIT", [])

        # las orugas patinan un poco, si no la simulacion sale perfecta
        slip = self.rnd.gauss(0, 0.35) if self.v else 0.0
        self.th = route.wrap_pi(self.th + (self.w * 0.97 + slip) * self.DT)
        self.x += self.v * math.cos(self.th) * self.DT
        self.y += self.v * math.sin(self.th) * self.DT

        half = self.w * route.TRACK_WIDTH_MM / 2
        self.seq += 1
        if self.field == "B" and self.phase == "WORK":
            level = self.irrigation.update(self.x, self.y)
        else:
            level = self.irrigation.level = 0
        line = json.dumps({
            "field": self.field, "irr": level,
            "seq": self.seq, "t": round(self.t, 3), "state": self.phase,
            "x": round(self.x, 1), "y": round(self.y, 1),
            "ang": round(math.degrees(self.th), 2), "e": round(self.e, 1),
            "v": round(self.v + self.rnd.gauss(0, 3) * bool(self.v), 1), "w": round(self.w, 3),
            "vl": round(self.v - half, 1), "vr": round(self.v + half, 1)})
        r = self.rnd.random() if self.faults else 1.0
        if r < 0.002:
            return                        # paquete perdido
        self.out.append(line[:len(line) // 2] if r < 0.004 else line)

    def read_lines(self):
        if self.realtime:
            time.sleep(0.005)
            now = time.monotonic()
            if now - self.next > 0.5:     # la laptop se durmio, no hay que ponerse al corriente
                self.next = now
            while self.next <= now:
                self.next += self.DT
                self._step()
        else:
            self._step()
        out, self.out = self.out, []
        return out


def make_adapter(kind, serial_port="", baud=115200, udp_port=5000):
    if kind == "Serial":
        return SerialAdapter(serial_port, baud)
    if kind == "UDP":
        return UdpAdapter(udp_port)
    return SimAdapter()


# ---------------------------------------------------------------- parser

class BadPacket(ValueError):
    """La linea es de telemetria pero llego cortada o con numeros malos."""


NUM = r"(-?\d+(?:\.\d+)?)"
RE_TRAJ = re.compile(r"TRAJ(?: ([A-Z]+))? t=%s x=%s y=%s ang=%s e=%s v=%s w=%s$" % ((NUM,) * 7))
RE_WAIT = re.compile(r"(?:WAIT )?cam=(OK|--) x=%s y=%s(?: ang=%s)?" % ((NUM,) * 3))
RE_LP = re.compile(r"LPdata x=%s m y=%s m angle=%s deg" % ((NUM,) * 3))
RE_TONE_Z = re.compile(r"TONE field ([AB]) received \(mag=%s, snr=%s dB\)" % (NUM, NUM))
RE_TONE_P = re.compile(r"(?:TONE CAN TX \w+|CMD) field=([12]) seq=\d+ mag=%s snr=%s dB" % (NUM, NUM))
RE_PHASE = re.compile(r"PHASE ([A-Z]+)(?: \(field ([AB])\))?")
RE_POINT = re.compile(r"WORK point (\d+)/(\d+) done")
RE_ZONE = re.compile(r"BEEP_ZONE ([1-4])\b")

EVENTS = (("Stopped by user", "STOPPED"), ("LPdata timeout", "NO_CAMERA"),
          ("OFF TRACK", "OFF_TRACK"), ("MCP2515 not", "CAN_ERROR"), ("MCP2515 lost", "CAN_ERROR"),
          ("Could not align", "ALIGN_FAILED"), ("DESTINATION REACHED", "DONE"),
          ("BACK IN BARN", "DONE"), ("MISSION DONE", "DONE"))

CSV_FIELDS = ("seq", "t", "state", "x", "y", "ang", "e", "v", "w", "vl", "vr", "tone", "mag", "snr")
NUMERIC = tuple(f for f in CSV_FIELDS if f != "state") + ("irr",)


class Parser:
    """Linea de texto -> dict con x, y (mm), ang (deg), e (mm), v (mm/s), w (rad/s)...

    None = linea normal de log que no trae datos. BadPacket = dato corrupto.
    """

    def parse(self, line):
        line = line.strip().strip("\x00")
        if not line:
            return None
        if line.startswith("{"):
            return self._json(line)
        if line.startswith("ZT,"):
            return self._csv(line)
        if line.startswith("G,"):
            return self._goertzel(line)

        if m := RE_ZONE.match(line):
            return dict(irr=int(m[1]))
        if line.startswith("TRAJ"):
            m = RE_TRAJ.match(line)
            if not m:
                raise BadPacket(line)
            t, x, y, ang, e, v, w = map(float, m.groups()[1:])
            return dict(t=t, x=x, y=y, ang=ang, e=e, v=v, w=w, state=m[1] or "WORK")
        if m := RE_LP.match(line):
            return dict(x=float(m[1]) * 1000, y=float(m[2]) * 1000, ang=float(m[3]))
        if m := RE_WAIT.match(line):
            p = dict(state="WAIT", v=0.0, w=0.0)
            if m[1] == "OK":
                p.update(x=float(m[2]), y=float(m[3]))
                if m[4]:
                    p["ang"] = float(m[4])
            return p
        if m := RE_TONE_Z.match(line):
            return dict(tone=1 if m[1] == "A" else 2, mag=float(m[2]), snr=float(m[3]))
        if m := RE_TONE_P.match(line):
            return dict(tone=int(m[1]), mag=float(m[2]), snr=float(m[3]))
        if m := RE_PHASE.match(line):
            return dict(state=m[1], field=m[2], phase_start=True)
        if m := RE_POINT.match(line):
            return dict(points=(int(m[1]), int(m[2])))
        for start, state in EVENTS:
            if line.startswith(start):
                return dict(state=state)
        if line.startswith(("START", "Fast lap START")):
            return dict(state="WORK", phase_start=True)
        if line.startswith("Tone ignored"):
            return dict(log=line)
        return None

    @staticmethod
    def _clean(d):
        out = {}
        for k in NUMERIC:
            if d.get(k) in (None, ""):
                continue
            try:
                out[k] = float(d[k])
            except (TypeError, ValueError):
                raise BadPacket(f"{k}={d[k]!r}")
            if not math.isfinite(out[k]):
                raise BadPacket(k)
        if ("x" in out) != ("y" in out):
            raise BadPacket("x and y must come together")
        if d.get("state"):
            out["state"] = str(d["state"]).upper()
        if d.get("field") in ("A", "B"):
            out["field"] = d["field"]
        if "irr" in out and out["irr"] not in (0, 1, 2, 3, 4):
            raise BadPacket("irr")
        for k in ("seq", "tone", "irr"):
            if k in out:
                out[k] = int(out[k])
        return out

    def _json(self, line):
        try:
            d = json.loads(line)
        except ValueError:
            raise BadPacket(line)
        if not isinstance(d, dict):
            raise BadPacket(line)
        if "markers" not in d:
            out = self._clean(d)
            if not out:
                raise BadPacket(line)
            return out
        # JSON de la camara: x, y en metros, angulo en grados
        for m in d["markers"] if isinstance(d["markers"], list) else []:
            if not isinstance(m, dict):
                continue
            mid = next((m[k] for k in ("id", "marker_id", "aruco_id") if k in m), None)
            if str(mid) != str(MARKER_ID):
                continue
            try:
                p = dict(x=float(m["x"]) * 1000, y=float(m["y"]) * 1000, ang=float(m["angle"]))
            except (KeyError, TypeError, ValueError):
                raise BadPacket(line)
            if not all(math.isfinite(v) for v in p.values()):
                raise BadPacket(line)
            return p
        return dict(no_marker=True)

    def _csv(self, line):
        body, star, chk = line.partition("*")
        if star:                          # checksum opcional: XOR de todo lo anterior al *
            x = 0
            for b in body.encode():
                x ^= b
            try:
                ok = int(chk, 16) == x
            except ValueError:
                ok = False
            if not ok:
                raise BadPacket("checksum")
        parts = body.split(",")[1:]
        if len(parts) != len(CSV_FIELDS):
            raise BadPacket(line)
        return self._clean(dict(zip(CSV_FIELDS, parts)))

    def _goertzel(self, line):
        # Microfono/main.c: G,ms,A900,A1200,resultado,snr_db,filtro
        f = line.split(",")
        try:
            a1, a2, snr = float(f[2]), float(f[3]), float(f[5])
            tone = {"900HZ": 1, "1200HZ": 2, "NONE": 0}[f[4]]
        except (IndexError, KeyError, ValueError):
            raise BadPacket(line)
        return dict(tone=tone, mag=max(a1, a2), snr=snr)


class Deriver:
    """Calcula lo que el paquete no trae. Los campos calculados van en 'calc'."""
    WINDOW_S = 0.3

    def __init__(self):
        self.hist = deque()
        self.t_off = None
        self.last_t = -math.inf

    def plot_time(self, p, now):
        # con t del robot la grafica sale bien aunque las lineas lleguen todas juntas
        # (la vuelta rapida imprime su log hasta el final)
        if "t" in p:
            t = None if self.t_off is None else p["t"] + self.t_off
            if t is None or t < self.last_t - 0.001 or t < now - 1.0:
                self.t_off = max(now, self.last_t) - p["t"]
                t = p["t"] + self.t_off
        else:
            t = max(now, self.last_t)
        self.last_t = t
        return t

    def add(self, p, now):
        p["pt"] = t = self.plot_time(p, now)
        calc = set()
        if "ang" in p:
            p["ang"] += CAM_ANGLE_OFFSET_DEG
        if "x" in p and "ang" in p and "v" not in p:
            th = math.radians(p["ang"])
            if self.hist and t - self.hist[-1][0] > 1.0:
                self.hist.clear()
            self.hist.append((t, p["x"], p["y"], th))
            while len(self.hist) > 2 and t - self.hist[1][0] >= self.WINDOW_S:
                self.hist.popleft()
            t0, x0, y0, th0 = self.hist[0]
            if t - t0 > 0.05:
                dth = route.wrap_pi(th - th0)
                mid = th0 + dth / 2
                p["v"] = ((p["x"] - x0) * math.cos(mid) + (p["y"] - y0) * math.sin(mid)) / (t - t0)
                p["w"] = dth / (t - t0)
                calc |= {"v", "w"}
        if "v" in p and "w" in p and "vl" not in p:
            half = p["w"] * route.TRACK_WIDTH_MM / 2       # igual que ruedas() en route.c
            p["vl"], p["vr"] = p["v"] - half, p["v"] + half
            calc |= {"vl", "vr"}
        p["calc"] = calc
        return p


# ---------------------------------------------------------------- hilo

class LinkStats:
    """Contadores de la conexion. Solo los escribe el hilo lector."""

    def __init__(self):
        self.good = self.dropped = self.corrupt = self.no_marker = 0
        self.has_seq = False
        self.last_seq = None
        self.last_rx = None
        self.times = deque(maxlen=400)

    def packet(self, p, now):
        self.good += 1
        self.last_rx = now
        self.times.append(now)
        if "seq" in p:
            s = p["seq"]
            if self.last_seq is not None and 1 < s - self.last_seq < 1000:
                self.dropped += s - self.last_seq - 1
            self.last_seq, self.has_seq = s, True   # si el numero baja es que reinicio el robot

    def rate_hz(self, now, window=2.0):
        ts = [t for t in self._times() if now - t <= window]
        return (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 and ts[-1] > ts[0] else 0.0

    def _times(self):
        while True:
            try:
                return list(self.times)
            except RuntimeError:          # el otro hilo agrego uno mientras se copiaba
                continue

    def status(self, now, is_open):
        if not is_open or self.last_rx is None:
            return "DISCONNECTED"
        age = now - self.last_rx
        ts = self._times()[-6:]
        period = (ts[-1] - ts[0]) / (len(ts) - 1) if len(ts) > 1 else 0.2
        # 500 ms = TIMEOUT_CAM_MS; esperando el tono el Zumo solo imprime 1 vez por segundo
        if age > 5.0:
            return "DISCONNECTED"
        return "STALE" if age > min(3.0, max(0.5, 3 * period)) else "CONNECTED"


class TelemetryWorker(QThread):
    """Lee el adaptador en su propio hilo. La ventana recoge con drain()."""
    link_message = Signal(str)

    def __init__(self, adapter, parent=None):
        super().__init__(parent)
        self.adapter = adapter
        self.stats = LinkStats()
        self.is_open = False
        self._queue = deque(maxlen=20000)
        self._stop_event = threading.Event()

    def drain(self):
        out = []
        while self._queue:
            out.append(self._queue.popleft())
        return out

    def stop(self):
        self._stop_event.set()
        self.wait(3000)

    def handle_line(self, line, parser, deriver, now):
        try:
            p = parser.parse(line)
        except BadPacket:
            self.stats.corrupt += 1
            return
        if p is None:
            return
        if p.pop("no_marker", False):
            self.stats.no_marker += 1         # llego la camara pero sin nuestro ArUco
            return
        self.stats.packet(p, now)
        self._queue.append(deriver.add(p, now))

    def run(self):
        parser, deriver = Parser(), Deriver()
        last_error = None
        while not self._stop_event.is_set():
            try:
                self.adapter.open()
                self.is_open, last_error = True, None
                self.link_message.emit(f"{self.adapter.name}: open")
                while not self._stop_event.is_set():
                    for line in self.adapter.read_lines():
                        self.handle_line(line, parser, deriver, time.monotonic())
            except Exception as ex:           # cable desconectado, puerto ocupado, etc
                if str(ex) != last_error:
                    last_error = str(ex)
                    self.link_message.emit(f"{self.adapter.name}: {ex} (retrying)")
            finally:
                self.is_open = False
                try:
                    self.adapter.close()
                except Exception:
                    pass
            self._stop_event.wait(1.0)
