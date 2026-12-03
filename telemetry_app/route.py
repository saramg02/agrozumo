"""Pista: waypoints, tramos (rectas y arcos) y avance de la vuelta.

Es la misma geometria de zumo/route.c para que el error lateral salga igual
(mm, + = izquierda del camino).
"""
import math
import re
from pathlib import Path

WAYPOINTS_H = Path(__file__).resolve().parent.parent / "zumo" / "waypoints.h"

# copia de zumo/waypoints.h por si la carpeta zumo no esta: nombre, x, y (mm), giro (deg)
DEFAULT_WAYPOINTS = [
    ("P14", -375, 159, 0), ("P1", -376, 1026, -180), ("P2", -227, 1042, 0),
    ("P3", -233, 340, 180), ("P4", -74, 312, 0), ("P5", -74, 1010, -180),
    ("P6", 65, 1033, 0), ("P7", 67, 372, 180), ("P8", 234, 330, 0),
    ("P9", 240, 1046, -180), ("P10", 364, 1056, 0), ("P11", 376, 139, -90),
    ("P12", 311, 84, 0), ("P13", -278, 81, -90),
]

BARN_A = (-680.0, 1040.0)   # mision.h

# mismos valores que zumo/config.h
TRACK_WIDTH_MM = 98.0       # ANCHO_ORUGAS_MM
CAMBIO_MM = 10.0
RADIO_WP_MM = 90.0
FUERA_PISTA_MM = 150.0
ARRANQUE_MAX_MM = 120.0


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


def load_waypoints(path=WAYPOINTS_H):
    """Lee la tabla de zumo/waypoints.h; si no se puede usa la copia de arriba."""
    num = r"\s*(-?\d+(?:\.\d*)?)f?\s*"
    fila = re.compile(r"^\s*\{" + ",".join([num] * 4) + r"\}\s*,?\s*(?://\s*(P\d+))?", re.M)
    try:
        texto = Path(path).read_text(encoding="utf-8", errors="replace")
    except OSError:
        return list(DEFAULT_WAYPOINTS)
    wps = [(m[5] or "", float(m[1]), float(m[2]), float(m[4])) for m in fila.finditer(texto)]
    return wps if len(wps) >= 2 else list(DEFAULT_WAYPOINTS)


class Segment:
    """Tramo de A a B. sweep (rad) != 0 es un arco de circulo."""

    def __init__(self, ax, ay, bx, by, sweep=0.0, target=""):
        self.ax, self.ay, self.bx, self.by = ax, ay, bx, by
        self.target = target
        dx, dy = bx - ax, by - ay
        chord = math.hypot(dx, dy)
        self.sweep = sweep if chord >= 1.0 else 0.0
        if self.sweep == 0.0:
            self.length = max(chord, 1e-6)
            self.kappa = 0.0
            return
        half = abs(sweep) / 2
        self.radius = chord / (2 * math.sin(half))
        h = self.radius * math.cos(half) * math.copysign(1, sweep)
        self.cx = (ax + bx) / 2 - dy / chord * h
        self.cy = (ay + by) / 2 + dx / chord * h
        self.length = self.radius * abs(sweep)
        self.kappa = math.copysign(1 / self.radius, sweep)

    def project(self, x, y):
        """Devuelve avance, error lateral (+ izq) y angulo del camino."""
        if self.sweep == 0.0:
            ux, uy = (self.bx - self.ax) / self.length, (self.by - self.ay) / self.length
            rx, ry = x - self.ax, y - self.ay
            return rx * ux + ry * uy, ux * ry - uy * rx, math.atan2(uy, ux)
        d = math.copysign(1, self.sweep)
        phi = math.atan2(y - self.cy, x - self.cx)
        phi_a = math.atan2(self.ay - self.cy, self.ax - self.cx)
        a = wrap_pi(phi - phi_a) * d
        if a < -(2 * math.pi - abs(self.sweep)) / 2:
            a += 2 * math.pi
        dist = math.hypot(x - self.cx, y - self.cy)
        return self.radius * a, d * (self.radius - dist), phi + d * math.pi / 2


def build_lap(wps):
    """Un tramo por waypoint, la vuelta cierra en el primero (P14)."""
    segs = []
    for i, (_, x, y, turn) in enumerate(wps):
        name, bx, by, _ = wps[(i + 1) % len(wps)]
        segs.append(Segment(x, y, bx, by, math.radians(turn), name))
    return segs


class LapTracker:
    """Sigue la vuelta con la pose. Marca cada waypoint en orden, como route.c."""

    def __init__(self, wps):
        self.wps = wps
        self.segs = build_lap(wps)
        self.reset()

    def reset(self):
        self.current = -1            # -1 = todavia no pasa por P14
        self.start_t = None
        self.reached = {}            # indice del tramo -> segundos desde la salida
        self.armed = True            # falso al terminar, hasta que se aleje de P14
        self.error = None

    @property
    def finished(self):
        return self.current >= len(self.segs)

    def target_name(self):
        if self.current < 0:
            return self.wps[0][0]
        return "-" if self.finished else self.segs[self.current].target

    def _start(self, t):
        self.reset()
        self.current = 0
        self.start_t = t

    def _mark(self, t):
        self.reached[self.current] = t - self.start_t
        self.current += 1
        if self.finished:
            self.armed = False

    def mark_up_to(self, count, t):
        """El firmware dijo 'WORK point count/14 done'."""
        if self.start_t is None:
            self._start(t)
        while self.current < min(count, len(self.segs)):
            self._mark(t)

    def update(self, x, y, t):
        """Devuelve el error lateral en mm, o None si el robot no va en la ruta."""
        home = math.hypot(x - self.wps[0][1], y - self.wps[0][2])
        self.error = None
        if self.finished:
            if home > ARRANQUE_MAX_MM * 1.5:
                self.armed = True
            if not (self.armed and home < RADIO_WP_MM):
                return None
            self._start(t)
        elif self.current < 0 and home < ARRANQUE_MAX_MM:
            self._start(t)
        elif 1 <= self.current < len(self.segs) - 1 and home < 40.0:
            self._start(t)           # lo regresaron a P14 a media vuelta
        if self.current < 0:
            return None
        if self.current == 0 and not self.reached and home < 30.0:
            self.start_t = t         # sigue parado en la salida, aun no corre el tiempo

        while not self.finished:
            s = self.segs[self.current]
            along, lateral, _ = s.project(x, y)
            near = math.hypot(x - s.bx, y - s.by) < RADIO_WP_MM
            if s.length - along <= CAMBIO_MM and near:
                self._mark(t)
                continue
            if abs(lateral) <= FUERA_PISTA_MM and -RADIO_WP_MM < along < s.length + RADIO_WP_MM:
                self.error = lateral
            break
        return self.error


# ---------------------------------------------------------------- campo B (gris)

ZUMO_DIR = WAYPOINTS_H.parent
BARN_B = (670.0, -1070.0)   # mision.h
PASS_L, PASS_R = (-680.0, -40.0), (680.0, -40.0)


def _read(name):
    try:
        return (ZUMO_DIR / name).read_text(encoding="utf-8", errors="replace")
    except OSError:
        return ""


def _define(text, name, default):
    m = re.search(r"#define\s+%s\s+(-?\d+(?:\.\d+)?)f?" % name, text)
    return float(m[1]) if m else default


_MISION = _read("mision.h")
WHITE_X = _define(_MISION, "ESQ_BLANCA_X", 540.0)
WHITE_Y = _define(_MISION, "ESQ_BLANCA_Y", -1130.0)
GRAY_SIDE = _define(_MISION, "GRIS_LADO_MM", 1150.0)
GRAY_MARGIN = _define(_MISION, "GRIS_MARGEN_MM", 150.0)
PASS_SEP = _define(_MISION, "PASADA_SEP_MM", 170.0)


class IrrigationMap:
    """Nivel 1 (claro) a 4 (oscuro), igual que zumo/zumbador.c: manda la zona del
    punto etiquetado mas cercano, con histeresis. Los puntos se leen de ese archivo."""
    IMG_X, IMG_Y, IMG_SIDE, HYSTERESIS = 516.0, 513.0, 503.0, 40.0

    def __init__(self):
        found = re.findall(r"\{\s*(\d+)\s*,\s*(\d+)\s*,\s*([1-4])\s*\}", _read("zumbador.c"))
        k = GRAY_SIDE / self.IMG_SIDE
        self.points = [(WHITE_X - (self.IMG_X - int(px)) * k, WHITE_Y + (self.IMG_Y - int(py)) * k, int(z))
                       for px, py, z in found]
        self.level = 0

    def update(self, x, y):
        if not self.points:
            return 0
        d = {}
        for wx, wy, z in self.points:
            d[z] = min(d.get(z, math.inf), math.hypot(x - wx, y - wy))
        best = min(d, key=d.get)
        if not self.level or (best != self.level and d[best] + self.HYSTERESIS < d[self.level]):
            self.level = best
        return self.level


def gray_route():
    """Pasadas del campo B, igual que fert_armar_pasadas() en fertilizar.c."""
    first = WHITE_X - GRAY_MARGIN
    n = max(1, min(12, int((first - (WHITE_X - GRAY_SIDE + GRAY_MARGIN)) // PASS_SEP) + 1))
    low, high = WHITE_Y + GRAY_MARGIN, WHITE_Y + GRAY_SIDE - GRAY_MARGIN
    wps = []
    for i in range(n):
        x, up = first - i * PASS_SEP, i % 2 == 0
        wps.append((x, low if up else high, 0.0))
        wps.append((x, high if up else low, 0.0 if i == n - 1 else (180.0 if up else -180.0)))
    return wps


def build_path(wps):
    """Camino abierto: lista de (x, y, giro)."""
    return [Segment(a[0], a[1], b[0], b[1], math.radians(a[2])) for a, b in zip(wps, wps[1:])]
