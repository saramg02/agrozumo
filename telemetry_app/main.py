"""Dashboard de telemetria del Zumo. Uso: python main.py [--source Simulation|UDP|Serial]"""
import argparse
import sys
import time
from collections import deque

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (QApplication, QCheckBox, QComboBox, QFrame, QGridLayout, QHBoxLayout,
                               QLabel, QListWidget, QMainWindow, QProgressBar, QPushButton,
                               QSpinBox, QSplitter, QVBoxLayout, QWidget)

import route
from map_widget import CalibrationDialog, MapWidget
from telemetry_worker import IRR_NAMES, PHASES, TONE_HZ, TelemetryWorker, make_adapter

BLUE, ORANGE, AQUA = "#3987e5", "#d95926", "#199e70"
GOOD, STALE, BAD, GRAY, ACTIVE = "#087808", "#8a5a00", "#b32d2d", "#55544f", "#1c5cab"
WINDOW_S = 20.0
# claro a oscuro, como el tapete
IRR_COLOR = {1: "#b7d3f6", 2: "#6da7ec", 3: "#2a78d6", 4: "#184f95"}
TONE_LABEL = {0: "Idle", 1: "Start field A", 2: "Start field B"}

STATE_COLOR = {"FOLLOWING_WAYPOINT": ACTIVE, "MOVING": ACTIVE, "ALIGNING": ACTIVE,
               "SETTLING": ACTIVE, "AUDIO_PAUSE": "#6250d6", "DONE": GOOD, "STOPPED": STALE,
               "ERROR": BAD}
ERRORS = {"NO_CAMERA": "Camera data lost", "OFF_TRACK": "Off track",
          "CAN_ERROR": "CAN chip (MCP2515) not responding", "ALIGN_FAILED": "Could not align at P14"}

STYLE = """
* { font-family: 'Segoe UI'; font-size: 13px; color: #f0efec; }
QMainWindow, QDialog, QWidget#root { background: #0d0d0d; }
QFrame#card { background: #1a1a19; border: 1px solid #2c2c2a; border-radius: 6px; }
QLabel { background: transparent; }
QLabel#title, QLabel#muted { color: #a5a49c; font-size: 12px; }
QLabel#big { font-size: 22px; font-weight: 600; }
QLabel#badge { font-size: 16px; font-weight: 700; border-radius: 6px; padding: 5px 12px; color: white; }
QPushButton, QComboBox, QSpinBox, QDoubleSpinBox { background: #2c2c2a; border: 1px solid #45443f;
    border-radius: 4px; padding: 4px 8px; }
QPushButton:hover { background: #3a3936; }
QPushButton:disabled, QComboBox:disabled, QSpinBox:disabled { color: #77766f; }
QComboBox QAbstractItemView { background: #2c2c2a; selection-background-color: #1c5cab; }
QListWidget, QTableWidget { background: #121211; border: 1px solid #2c2c2a; font-size: 12px; }
QHeaderView::section { background: #2c2c2a; border: none; padding: 3px; }
QGroupBox { border: 1px solid #45443f; border-radius: 6px; margin-top: 10px; padding-top: 8px; }
QGroupBox::title { subcontrol-origin: margin; left: 8px; }
QProgressBar { background: #2c2c2a; border: none; border-radius: 4px; max-height: 16px; text-align: center; }
QProgressBar::chunk { background: #256abf; border-radius: 4px; }
QSplitter::handle { background: #2c2c2a; }
"""


def label(text="", name=""):
    w = QLabel(text)
    w.setObjectName(name)
    return w


def card(title):
    f = QFrame()
    f.setObjectName("card")
    lay = QVBoxLayout(f)
    lay.setContentsMargins(10, 6, 10, 8)
    lay.setSpacing(4)
    lay.addWidget(label(title, "title"))
    return f, lay


class LivePlot(pg.PlotWidget):
    """Grafica que se recorre sola. Al pasar el mouse muestra los valores."""

    def __init__(self, title, unit, series, min_span):
        super().__init__(background="#1a1a19")
        self.series = series                 # [(clave, nombre, color)]
        self.min_span = min_span
        self.data = deque(maxlen=12000)      # (t, valores...)
        self.setMouseEnabled(False, False)
        self.setMenuEnabled(False)
        self.hideButtons()
        self.showGrid(y=True, alpha=0.15)
        self.setTitle(f"{title} ({unit})", color="#c3c2b7", size="9pt")
        for ax in ("left", "bottom"):
            self.getAxis(ax).setPen("#45443f")
            self.getAxis(ax).setTextPen("#a5a49c")
        self.getAxis("left").setWidth(44)
        self.addItem(pg.InfiniteLine(0, angle=0, pen=pg.mkPen("#6b6a64", width=1)))
        if len(series) > 1:
            self.addLegend(offset=(4, 2), labelTextColor="#f0efec", colCount=len(series),
                           brush=pg.mkBrush(26, 26, 25, 200))
        self.curves = [self.plot(pen=pg.mkPen(c, width=2), name=n, connect="finite")
                       for _, n, c in series]
        self.cursor = pg.InfiniteLine(angle=90, pen=pg.mkPen("#a5a49c", width=1))
        self.tip = pg.TextItem(color="#f0efec", fill=pg.mkBrush(13, 13, 13, 230))
        for it in (self.cursor, self.tip):
            it.setZValue(50)
            it.hide()
            self.addItem(it, ignoreBounds=True)
        self.mouse_x = None
        self.scene().sigMouseMoved.connect(self._moved)
        self.setXRange(-WINDOW_S, 0, padding=0)

    def _moved(self, pos):
        vb = self.getViewBox()
        self.mouse_x = vb.mapSceneToView(pos).x() if vb.sceneBoundingRect().contains(pos) else None

    def leaveEvent(self, ev):
        self.mouse_x = None
        super().leaveEvent(ev)

    def add(self, t, p):
        vals = [p.get(k) for k, _, _ in self.series]
        self.data.append((t, *[np.nan if v is None else v for v in vals]))

    def redraw(self, t_now):
        while self.data and self.data[0][0] < t_now - WINDOW_S - 1:
            self.data.popleft()
        a = np.array(self.data, float).reshape(-1, len(self.series) + 1)
        x = a[:, 0] - t_now
        for i, c in enumerate(self.curves):
            c.setData(x, a[:, i + 1])
        ok = a[:, 1:][np.isfinite(a[:, 1:])]
        lo, hi = (min(0, ok.min()), max(0, ok.max())) if ok.size else (0, 0)
        pad = max(0.0, self.min_span - (hi - lo)) / 2 + 0.12 * (hi - lo)
        top = hi + pad + (0.45 * (hi - lo + 2 * pad) if len(self.series) > 1 else 0)  # lugar para la leyenda
        self.setYRange(lo - pad, top, padding=0)

        show = self.mouse_x is not None and len(x) > 0
        self.cursor.setVisible(show)
        self.tip.setVisible(show)
        if show:
            i = int(np.argmin(np.abs(x - self.mouse_x)))
            txt = [f"{x[i]:.1f} s"]
            for k, (_, name, _) in enumerate(self.series):
                v = a[i, k + 1]
                txt.append(f"{name}: {v:.2f}" if np.isfinite(v) else f"{name}: -")
            self.cursor.setPos(x[i])
            self.tip.setText("\n".join(txt))
            self.tip.setAnchor((1, 0) if x[i] > -WINDOW_S / 2 else (0, 0))
            self.tip.setPos(x[i], top)


class MainWindow(QMainWindow):
    def __init__(self, source="Simulation", udp_port=5001, serial_port=""):
        super().__init__()
        self.setWindowTitle("Zumo tractor telemetry")
        self.resize(1500, 900)
        self.worker = None
        self.calib_dialog = None
        self.tracker = route.LapTracker(route.load_waypoints())
        self._build()
        self._reset_live()
        self.udp_port.setValue(udp_port)
        if serial_port:
            self.serial_port.setEditText(serial_port)
        self.source.setCurrentText("UDP" if source == "Simulation" else source)
        self.source.currentTextChanged.connect(self._source_changed)
        self.sim.toggled.connect(self._sim_toggled)
        self._source_changed()

        self.frame = 0
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.timer.timeout.connect(self._tick)
        self.timer.start(16)
        if source == "Simulation":
            self.sim.setChecked(True)        # esto arranca la simulacion
        else:
            self.connect_source()

    # ---------------------------------------------------------- ventana
    def _build(self):
        root = QWidget()
        root.setObjectName("root")
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(8, 8, 8, 8)

        bar = QHBoxLayout()
        self.sim = QCheckBox("Simulation mode")
        self.source = QComboBox()
        self.source.addItems(["UDP", "Serial"])
        self.udp_port = QSpinBox()
        self.udp_port.setRange(1, 65535)
        self.serial_port = QComboBox()
        self.serial_port.setEditable(True)
        self.serial_port.setMinimumWidth(110)
        self.refresh_ports = QPushButton("Refresh ports")
        self.refresh_ports.clicked.connect(self._list_ports)
        self.connect_btn = QPushButton("Connect")
        self.connect_btn.clicked.connect(self._toggle_connection)
        region = QComboBox()
        region.addItems(["Full mat", "Field A (green)", "Field B (gray)"])
        calib, clear, lap = QPushButton("Calibrate map"), QPushButton("Clear trail"), QPushButton("Reset lap")
        for w in (self.sim, self.source, self.udp_port, self.serial_port, self.refresh_ports,
                  self.connect_btn):
            bar.addWidget(w)
        bar.addStretch()
        for w in (label("View", "muted"), region, calib, clear, lap):
            bar.addWidget(w)
        outer.addLayout(bar)

        split = QSplitter(Qt.Orientation.Horizontal)
        outer.addWidget(split, 1)

        # mapa y lista de waypoints
        left = QWidget()
        ll = QHBoxLayout(left)
        ll.setContentsMargins(0, 0, 0, 0)
        col = QVBoxLayout()
        self.map = MapWidget(self.tracker)
        self.map_info = label("Mouse: -", "muted")
        col.addWidget(self.map, 1)
        col.addWidget(self.map_info)
        ll.addLayout(col, 1)
        wp_card, wl = card("Waypoints")
        wp_card.setFixedWidth(150)
        self.wp_title = label("", "muted")
        self.wp_list = QListWidget()
        wl.addWidget(self.wp_title)
        wl.addWidget(self.wp_list)
        ll.addWidget(wp_card)
        split.addWidget(left)

        region.currentTextChanged.connect(self.map.show_region)
        calib.clicked.connect(self._open_calibration)
        clear.clicked.connect(self.map.clear_trail)
        lap.clicked.connect(self._reset_lap)
        self.map.hover_mm.connect(lambda x, y: self.map_info.setText(f"Mouse: x={x:.0f} mm  y={y:.0f} mm"))

        # derecha
        right = QWidget()
        rl = QVBoxLayout(right)
        rl.setContentsMargins(0, 0, 0, 0)
        rl.setSpacing(6)
        c, lay = card("Robot state")
        row = QHBoxLayout()
        self.badge = label("NO DATA", "badge")
        self.state_detail = label("", "muted")
        row.addWidget(self.badge)
        row.addWidget(self.state_detail, 1)
        lay.addLayout(row)
        rl.addWidget(c)

        c, lay = card("Irrigation level, track B (1 = lightest gray, 4 = darkest)")
        row = QHBoxLayout()
        self.irr_text = label("-", "big")
        self.irr_text.setMinimumWidth(170)
        row.addWidget(self.irr_text)
        self.irr_blocks = []
        for n in range(1, 5):
            b = label(str(n), "badge")
            b.setAlignment(Qt.AlignmentFlag.AlignCenter)
            row.addWidget(b, 1)
            self.irr_blocks.append(b)
        lay.addLayout(row)
        rl.addWidget(c)

        c, lay = card("Live values")
        grid = QGridLayout()
        self.values = {}
        items = [("e", "Lat. error (mm)"), ("v", "v (mm/s)"), ("w", "ω (rad/s)"),
                 ("vl", "Left (mm/s)"), ("vr", "Right (mm/s)")]
        for i, (k, name) in enumerate(items):
            grid.addWidget(label(name, "title"), 0, i)
            self.values[k] = label("-", "big")
            grid.addWidget(self.values[k], 1, i)
            grid.setColumnStretch(i, 1)
        lay.addLayout(grid)
        self.calc_note = label(" ", "muted")
        lay.addWidget(self.calc_note)
        rl.addWidget(c)

        self.plots = [
            LivePlot("Lateral error, + = left of the path", "mm", [("e", "e", BLUE)], 20),
            LivePlot("Speed", "mm/s", [("v", "v", BLUE), ("vl", "left wheel", ORANGE),
                                       ("vr", "right wheel", AQUA)], 100),
            LivePlot("Turn rate ω, + = left", "rad/s", [("w", "ω", BLUE)], 1)]
        for p in self.plots:
            p.setMinimumHeight(95)
            rl.addWidget(p, 1)

        low = QHBoxLayout()
        c, lay = card("Communication")
        self.comm_badge = label("DISCONNECTED", "badge")
        lay.addWidget(self.comm_badge)
        grid = QGridLayout()
        self.comm = {}
        for i, (k, name) in enumerate([("hz", "Packet rate"), ("age", "Since last packet"),
                                       ("good", "Good packets"), ("drop", "Dropped"),
                                       ("bad", "Corrupted"), ("nomark", "Without our ArUco")]):
            grid.addWidget(label(name, "muted"), i, 0)
            self.comm[k] = label("-")
            grid.addWidget(self.comm[k], i, 1, Qt.AlignmentFlag.AlignRight)
        lay.addLayout(grid)
        self.link_text = label("", "muted")
        self.link_text.setWordWrap(True)
        lay.addWidget(self.link_text)
        lay.addStretch()
        low.addWidget(c, 1)

        c, lay = card("Audio tones")
        row = QHBoxLayout()
        self.tone_hz, self.tone_name = label("- Hz", "big"), label("Idle")
        row.addWidget(self.tone_hz)
        row.addStretch()
        row.addWidget(self.tone_name)
        lay.addLayout(row)
        self.tone_bar = QProgressBar()
        self.tone_bar.setRange(0, 30)        # dB de SNR
        self.tone_mag = label("", "muted")
        lay.addWidget(self.tone_bar)
        lay.addWidget(self.tone_mag)
        self.log = QListWidget()
        self.log.setMinimumHeight(90)
        self.log.setMaximumHeight(130)
        lay.addWidget(self.log, 1)
        low.addWidget(c, 1)
        rl.addLayout(low)
        split.addWidget(right)
        right.setMinimumWidth(480)
        split.setChildrenCollapsible(False)
        split.setStretchFactor(0, 6)
        split.setStretchFactor(1, 4)
        split.setSizes([900, 600])
        self._list_ports()

    def _list_ports(self):
        from serial.tools import list_ports
        keep = self.serial_port.currentText()
        self.serial_port.clear()
        self.serial_port.addItems([p.device for p in list_ports.comports()])
        if keep:
            self.serial_port.setEditText(keep)

    def _open_calibration(self):
        if self.calib_dialog is None:
            self.calib_dialog = CalibrationDialog(self.map, self)
            self.calib_dialog.finished.connect(lambda _: setattr(self, "calib_dialog", None))
        self.calib_dialog.show()
        self.calib_dialog.raise_()

    # ---------------------------------------------------------- conexion
    def _source_changed(self):
        is_sim = self.sim.isChecked()
        serial = self.source.currentText() == "Serial"
        self.udp_port.setVisible(not serial)
        self.serial_port.setVisible(serial)
        self.refresh_ports.setVisible(serial)
        for w in (self.source, self.udp_port, self.serial_port, self.refresh_ports, self.connect_btn):
            w.setEnabled(not is_sim)
        if not is_sim:
            self.disconnect_source()

    def _sim_toggled(self, on):
        self.disconnect_source()
        self._reset_live()                   # que no queden datos simulados en pantalla
        self._source_changed()
        if on:
            self.connect_source()

    def _toggle_connection(self):
        if self.worker:
            self.disconnect_source()
        else:
            self.connect_source()

    def connect_source(self):
        self.disconnect_source()
        kind = "Simulation" if self.sim.isChecked() else self.source.currentText()
        port = self.serial_port.currentText().strip()
        if kind == "Serial" and not port:
            self.link_text.setText("Choose a COM port first")
            return
        self._reset_live()
        self.worker = TelemetryWorker(make_adapter(kind, port, 115200, self.udp_port.value()), self)
        self.worker.link_message.connect(self.link_text.setText)
        self.worker.start()
        self.connect_btn.setText("Disconnect")

    def disconnect_source(self):
        if self.worker:
            self.worker.stop()
            self.worker.deleteLater()
            self.worker = None
            self.link_text.setText("Stopped")
        self.connect_btn.setText("Connect")

    def closeEvent(self, ev):
        self.timer.stop()
        self.disconnect_source()
        super().closeEvent(ev)

    # ---------------------------------------------------------- datos
    def _reset_live(self):
        self.state, self.field = None, None
        self._show_irrigation(0)
        self.last = {}
        self.calc = set()
        self.last_pt = time.monotonic()
        self.tone_until = 0.0
        self.last_tone = (0, 0.0)
        for p in self.plots:
            p.data.clear()
        self.log.clear()
        self.map.clear_trail()
        self.map.clear_robot()
        self._show_tone(0, None, None)
        self._set_state("NO DATA", "")
        self._reset_lap()

    def _reset_lap(self):
        self.tracker.reset()
        self._lap_changed()

    def _lap_key_now(self):
        return self.tracker.current, len(self.tracker.reached)

    def _lap_changed(self):
        tr = self.tracker
        self._lap_key = self._lap_key_now()
        self.map.refresh_waypoints()
        self.wp_list.clear()
        for i, s in enumerate(tr.segs):
            if i in tr.reached:
                txt = f"✓ {s.target}   {tr.reached[i]:.1f} s"
            else:
                mark = "◆" if i == max(tr.current, 0) else "○"
                txt = f"{mark} {s.target or 'point'}"
            self.wp_list.addItem(txt)
        self.wp_title.setText(f"{len(tr.reached)}/{len(tr.segs)} reached")

    def _set_state(self, name, detail):
        self.badge.setText(name)
        self.badge.setStyleSheet(f"background: {STATE_COLOR.get(name, GRAY)};")
        self.state_detail.setText(detail)

    def _apply_state(self):
        s = self.state
        if s is None:                        # solo camara: el estado se deduce
            if "x" not in self.last:
                return
            moving = abs(self.last.get("v") or 0) > 30 or abs(self.last.get("w") or 0) > 0.5
            name = "IDLE"
            if moving:
                name = "MOVING" if self.tracker.error is None else "FOLLOWING_WAYPOINT"
            self._set_state(name, f"Guessed from the camera, next {self.tracker.target_name()}")
        elif s in ERRORS or s.startswith("ERROR"):
            self._set_state("ERROR", ERRORS.get(s, ""))
        else:
            detail = [f"Firmware phase {s}"] if s in PHASES else []
            if s == "WORK" and self.field != "B":
                detail.append(f"next {self.tracker.target_name()}")
            elif self.field and s != "WAIT":
                detail.append(f"field {self.field}")
            self._set_state(PHASES.get(s, s), ", ".join(detail))

    def _show_irrigation(self, level):
        self.irr = level
        self.irr_text.setText(f"Level {level}  {IRR_NAMES[level]}" if level else "-")
        for n, b in enumerate(self.irr_blocks, 1):
            if n <= level:
                ink = "#0b0b0b" if n < 3 else "#ffffff"
                b.setStyleSheet(f"background: {IRR_COLOR[n]}; color: {ink};")
            else:
                b.setStyleSheet("background: #2c2c2a; color: #77766f;")

    def _show_tone(self, tone, mag, snr):
        self.tone_hz.setText(f"{TONE_HZ[tone]:.0f} Hz" if tone in TONE_HZ else "- Hz")
        self.tone_name.setText(TONE_LABEL.get(tone, f"Unknown ({tone})"))
        self.tone_bar.setValue(int(max(0, min(30, snr or 0))))
        self.tone_bar.setFormat("no signal" if snr is None else f"SNR {snr:.0f} dB")
        self.tone_mag.setText("Magnitude -" if mag is None else f"Magnitude {mag:.1f}")

    def _add_log(self, text):
        self.log.addItem(time.strftime("%H:%M:%S  ") + text)
        while self.log.count() > 200:
            self.log.takeItem(0)
        self.log.scrollToBottom()

    def _handle(self, p, now):
        t = p["pt"]
        self.last_pt = max(self.last_pt, t)
        if p.get("phase_start") and p["state"] == "WORK" and self.state != "WORK" and p.get("field") != "B":
            self.tracker.reset()
        if "state" in p:
            self.state = p["state"]
        if p.get("field"):
            self.field = p["field"]
        if "irr" in p:
            if p["irr"] != self.irr:
                self._show_irrigation(p["irr"])
        elif self.irr and p.get("state", "WORK") != "WORK":
            self._show_irrigation(0)         # por serial el nivel solo llega cuando cambia
        if "points" in p and p["points"][1] == len(self.tracker.segs) and self.field != "B":
            self.tracker.mark_up_to(p["points"][0], t)

        if "x" in p:
            self.map.set_pose(p["x"], p["y"], p.get("ang", self.last.get("ang")))
            # la lista de puntos es la vuelta del campo A
            if self.state in (None, "WORK", "FOLLOWING_WAYPOINT") and self.field != "B":
                e = self.tracker.update(p["x"], p["y"], t)
                if "e" not in p and e is not None:
                    p["e"] = e
                    p["calc"].add("e")
        if "x" in p or "v" in p or "e" in p:
            self.last.update({k: p[k] for k in ("x", "y", "ang") if k in p})
            self.last.update({k: p.get(k) for k in self.values})
            self.calc = p["calc"]
            for pl in self.plots:
                pl.add(t, p)

        if "tone" in p:
            tone = p["tone"]
            # sin tono solo se actualiza si el paquete trae la senal del microfono
            if tone or "snr" in p or now > self.tone_until:
                self._show_tone(tone, p.get("mag"), p.get("snr"))
            if tone or "snr" in p:
                self.tone_until = now + 3.0  # ESPERA_CMD_MS
            # el mismo tono seguido se anota una sola vez
            if tone and (tone != self.last_tone[0] or now - self.last_tone[1] > 1.0):
                txt = f"{TONE_HZ.get(tone, 0):.0f} Hz  {TONE_LABEL.get(tone, '?')}"
                if "snr" in p:
                    txt += f"  SNR {p['snr']:.0f} dB"
                self._add_log(txt)
            if tone:
                self.last_tone = (tone, now)
        elif "log" in p:
            self._add_log(p["log"])

    def _tick(self):
        now = time.monotonic()
        self.frame += 1
        packets = self.worker.drain() if self.worker else []
        for p in packets:
            self._handle(p, now)
        if packets:
            self.map.refresh()
            if self._lap_key_now() != self._lap_key:
                self._lap_changed()
        if self.frame % 2 == 0:              # graficas a la mitad, mapa en cada cuadro
            t = max(now, self.last_pt) if self.worker else self.last_pt
            for pl in self.plots:
                pl.redraw(t)
        if self.frame % 6 == 0:
            self._slow_update(now)

    def _slow_update(self, now):
        fmt = {"e": "{:+.0f}", "v": "{:.0f}", "w": "{:+.2f}", "vl": "{:.0f}", "vr": "{:.0f}"}
        for k, w in self.values.items():
            v = self.last.get(k)
            w.setText("-" if v is None else fmt[k].format(v))
        names = {"e": "error", "v": "v", "w": "ω", "vl": "left wheel", "vr": "right wheel"}
        calc = [names[k] for k in names if k in self.calc]
        self.calc_note.setText("Calculated by the app, not sent by the robot: " + ", ".join(calc)
                               if calc else " ")
        self._apply_state()
        if self.tone_until and now > self.tone_until:
            self.tone_until = 0.0
            self._show_tone(0, None, None)

        if not self.worker:
            self.comm_badge.setText("DISCONNECTED")
            self.comm_badge.setStyleSheet(f"background: {GRAY};")
            return
        s = self.worker.stats
        st = s.status(now, self.worker.is_open)
        self.comm_badge.setText(st)
        self.comm_badge.setStyleSheet(
            f"background: {dict(CONNECTED=GOOD, STALE=STALE).get(st, BAD)};")
        self.comm["hz"].setText(f"{s.rate_hz(now):.1f} Hz")
        self.comm["age"].setText("-" if s.last_rx is None else f"{max(0, now - s.last_rx) * 1000:.0f} ms")
        self.comm["good"].setText(str(s.good))
        self.comm["drop"].setText(str(s.dropped) if s.has_seq else "needs seq")
        self.comm["bad"].setText(str(s.corrupt))
        self.comm["nomark"].setText(str(s.no_marker))


def setup_app():
    app = QApplication.instance() or QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    app.styleHints().setColorScheme(Qt.ColorScheme.Dark)
    app.setStyleSheet(STYLE)
    return app


def main():
    ap = argparse.ArgumentParser(description="Zumo tractor telemetry dashboard")
    ap.add_argument("--source", choices=["Simulation", "UDP", "Serial"], default="Simulation")
    ap.add_argument("--udp-port", type=int, default=5001,
                    help="5001 = robot telemetry from the Pico, 5000 = camera only")
    ap.add_argument("--serial-port", default="", help="for example COM5")
    a = ap.parse_args()
    app = setup_app()
    win = MainWindow(a.source, a.udp_port, a.serial_port)
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
