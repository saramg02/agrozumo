"""Mapa: foto de la pista, calibracion mm -> pixel, robot, rastro y waypoints."""
import json
import math
from collections import deque
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QPointF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QImage, QPolygonF
from PySide6.QtWidgets import (QComboBox, QDialog, QDoubleSpinBox, QFormLayout, QGraphicsPolygonItem,
                               QGroupBox, QHBoxLayout, QLabel, QMessageBox, QPushButton,
                               QTableWidget, QTableWidgetItem, QVBoxLayout)

HERE = Path(__file__).resolve().parent
TRACK_IMAGE = HERE / "assets" / "track.png"
CALIBRATION_FILE = HERE / "calibration.json"
UNITS = {"mm": 1.0, "cm": 10.0, "m": 1000.0}

# ajuste por minimos cuadrados de los 14 puntos de la foto contra waypoints.h
# (error rms 0.2 px). Renglones: pixel_x, pixel_y = a*x + b*y + c con x, y en mm
DEFAULT_MATRIX = [[0.530540, -0.0000701, 427.2661],
                  [-0.0001163, -0.548246, 806.1102]]

PENDING, REACHED, NEXT = "#e66767", "#0ca30c", "#fab219"


class Calibration:
    def __init__(self, matrix=None, method="default"):
        self.m = np.array(DEFAULT_MATRIX if matrix is None else matrix, float)
        if self.m.shape != (2, 3) or not np.isfinite(self.m).all() \
                or abs(np.linalg.det(self.m[:, :2])) < 1e-6:
            raise ValueError("The reference points do not define a valid map")
        self.method = method

    def to_px(self, x, y):
        a = self.m
        return a[0, 0] * x + a[0, 1] * y + a[0, 2], a[1, 0] * x + a[1, 1] * y + a[1, 2]

    def to_mm(self, px, py):
        return np.linalg.solve(self.m[:, :2], np.array([px, py], float) - self.m[:, 2])

    @classmethod
    def from_points(cls, world, pixels):
        """2 puntos = escala + rotacion; 3 o mas = afin por minimos cuadrados."""
        w, p = np.array(world, float), np.array(pixels, float)
        if len(w) < 2:
            raise ValueError("At least 2 points are needed")
        if len(w) == 2:
            # y del mundo hacia arriba, y de la imagen hacia abajo:
            # px = a x + b y + c ; py = b x - a y + d
            A, rhs = [], []
            for (x, y), (u, v) in zip(w, p):
                A += [[x, y, 1, 0], [-y, x, 0, 1]]
                rhs += [u, v]
            if np.allclose(w[0], w[1]) or np.allclose(p[0], p[1]):
                raise ValueError("The two points must be different")
            a, b, c, d = np.linalg.solve(np.array(A, float), np.array(rhs, float))
            return cls([[a, b, c], [b, -a, d]], "2 points")
        sv = np.linalg.svd(w - w.mean(0), compute_uv=False)
        if sv[0] == 0 or sv[1] / sv[0] < 0.02:
            raise ValueError("The points are in one line; pick one off to the side")
        m, *_ = np.linalg.lstsq(np.column_stack([w, np.ones(len(w))]), p, rcond=None)
        return cls(m.T, f"{len(w)} points")

    @classmethod
    def from_bounds(cls, x_min, x_max, y_min, y_max, width, height):
        """Coordenadas de las orillas de la foto completa."""
        if x_max <= x_min or y_max <= y_min:
            raise ValueError("max must be greater than min")
        sx, sy = width / (x_max - x_min), height / (y_max - y_min)
        return cls([[sx, 0, -x_min * sx], [0, -sy, y_max * sy]], "photo edges")

    def error_px(self, world, pixels):
        d = [math.dist(self.to_px(*w), p) for w, p in zip(world, pixels)]
        return math.sqrt(sum(e * e for e in d) / len(d))

    def save(self, path=CALIBRATION_FILE):
        Path(path).write_text(json.dumps({"method": self.method, "units": "mm",
                                          "matrix": self.m.tolist()}, indent=2), encoding="utf-8")

    @classmethod
    def load(cls, path=CALIBRATION_FILE):
        try:
            d = json.loads(Path(path).read_text(encoding="utf-8"))
            return cls(d["matrix"], d.get("method", "file"))
        except (OSError, ValueError, KeyError, TypeError):
            return cls()


class MapWidget(pg.PlotWidget):
    clicked_px = Signal(float, float)
    hover_mm = Signal(float, float)

    def __init__(self, tracker, image_path=TRACK_IMAGE, parent=None):
        super().__init__(parent, background="#0d0d0d")
        self.tracker = tracker
        img = QImage(str(image_path))
        if img.isNull():
            raise FileNotFoundError(f"Track photo not found: {image_path}")
        img = img.convertToFormat(QImage.Format.Format_RGB888)
        self.img_w, self.img_h = img.width(), img.height()
        arr = np.frombuffer(img.constBits(), np.uint8).reshape(self.img_h, img.bytesPerLine())
        arr = arr[:, :self.img_w * 3].reshape(self.img_h, self.img_w, 3).copy()

        self.hideAxis("left")
        self.hideAxis("bottom")
        self.setMenuEnabled(False)
        self.hideButtons()
        vb = self.getViewBox()
        vb.setAspectLocked(True)
        vb.invertY(True)                     # trabajamos en pixeles de la foto
        self.image = pg.ImageItem(arr, axisOrder="row-major")
        self.image.setOpacity(0.8)
        self.addItem(self.image)

        self.trail = deque(maxlen=6000)      # en mm, asi sobrevive a recalibrar
        self.trail_dirty = False
        self.trail_halo = pg.PlotCurveItem(pen=pg.mkPen("#ffffff", width=5), connect="finite")
        self.trail_curve = pg.PlotCurveItem(pen=pg.mkPen("#3987e5", width=3), connect="finite")
        self.wp_dots = pg.ScatterPlotItem()
        self.addItem(self.trail_halo)
        self.addItem(self.trail_curve)
        self.addItem(self.wp_dots)

        self.wp_labels = []
        for _ in tracker.segs:
            t = pg.TextItem("", color="#ffffff", fill=pg.mkBrush(0, 70, 0, 215))
            t.setFont(QFont("Segoe UI", 8))
            t.setZValue(20)
            self.addItem(t)
            self.wp_labels.append(t)

        self.body = QGraphicsPolygonItem()
        self.body.setPen(pg.mkPen("#ffffff", width=2))
        self.body.setBrush(QColor(57, 135, 229, 130))
        self.arrow = QGraphicsPolygonItem()
        self.arrow.setPen(pg.mkPen("#0d0d0d", width=1))
        self.arrow.setBrush(QColor("#fab219"))
        for it, z in ((self.body, 30), (self.arrow, 31)):
            it.setZValue(z)
            it.setVisible(False)
            self.addItem(it)

        self.calib_dots = pg.ScatterPlotItem(size=18, symbol="+", pen=pg.mkPen("#d55181", width=3))
        self.calib_dots.setZValue(40)
        self.addItem(self.calib_dots)

        self.pose = None
        self.calib = Calibration.load()
        self.refresh_waypoints()
        self.show_region("Full mat")
        self.scene().sigMouseClicked.connect(self._on_click)
        self.scene().sigMouseMoved.connect(self._on_move)

    # ---- vista y mouse ----
    def show_region(self, name):
        h = self.img_h
        y0, y1 = {"Field A (green)": (0.08 * h, 0.5 * h),
                  "Field B (gray)": (0.5 * h, 0.92 * h)}.get(name, (0, h))
        self.setRange(xRange=(0, self.img_w), yRange=(y0, y1), padding=0.01)

    def _scene_to_px(self, pos):
        p = self.getViewBox().mapSceneToView(pos)
        return p.x(), p.y()

    def _on_click(self, ev):
        if ev.button() == Qt.MouseButton.LeftButton:
            px, py = self._scene_to_px(ev.scenePos())
            if 0 <= px <= self.img_w and 0 <= py <= self.img_h:
                self.clicked_px.emit(px, py)

    def _on_move(self, pos):
        self.hover_mm.emit(*map(float, self.calib.to_mm(*self._scene_to_px(pos))))

    # ---- datos ----
    def set_calibration(self, calib):
        self.calib = calib
        self.trail_dirty = True
        self.refresh_waypoints()
        self.refresh()

    def set_pose(self, x, y, ang_deg):
        self.pose = (x, y, ang_deg)
        if self.trail:
            d = math.hypot(x - self.trail[-1][0], y - self.trail[-1][1])
            if d < 2:
                return
            if d > 300:                      # brinco grande (lo cargaron), se corta el rastro
                self.trail.append((math.nan, math.nan))
        self.trail.append((x, y))
        self.trail_dirty = True

    def clear_trail(self):
        self.trail.clear()
        self.trail_dirty = True
        self.refresh()

    def clear_robot(self):
        self.pose = None
        self.refresh()

    def refresh(self):
        """Dibuja rastro y robot, se llama una vez por cuadro."""
        if self.trail_dirty:
            self.trail_dirty = False
            a = np.array(self.trail, float).reshape(-1, 2)
            px, py = self.calib.to_px(a[:, 0], a[:, 1])
            self.trail_halo.setData(px, py)
            self.trail_curve.setData(px, py)
        visible = self.pose is not None
        self.body.setVisible(visible)
        self.arrow.setVisible(visible and self.pose[2] is not None)
        if not visible:
            return
        x, y, ang = self.pose
        th = math.radians(ang or 0.0)

        def poly(pts):
            out = QPolygonF()
            for fx, fy in pts:               # adelante, izquierda en mm
                wx = x + fx * math.cos(th) - fy * math.sin(th)
                wy = y + fx * math.sin(th) + fy * math.cos(th)
                out.append(QPointF(*map(float, self.calib.to_px(wx, wy))))
            return out
        self.body.setPolygon(poly([(50, 49), (50, -49), (-50, -49), (-50, 49)]))
        self.arrow.setPolygon(poly([(85, 0), (-30, 34), (-12, 0), (-30, -34)]))

    def refresh_waypoints(self):
        tr, spots = self.tracker, []
        mid_y = sum(s.by for s in tr.segs) / len(tr.segs)
        for i, s in enumerate(tr.segs):
            px, py = self.calib.to_px(s.bx, s.by)
            if i in tr.reached:
                color, size, sym = REACHED, 20, "o"
            elif i == max(tr.current, 0):
                color, size, sym = NEXT, 20, "d"
            else:
                color, size, sym = PENDING, 13, "o"
            spots.append(dict(pos=(px, py), size=size, symbol=sym, brush=pg.mkBrush(color),
                              pen=pg.mkPen("#ffffff", width=2)))
            lab = self.wp_labels[i]
            lab.setVisible(i in tr.reached)
            if i in tr.reached:
                lab.setText(f"✓{tr.reached[i]:.1f}")
                # los de arriba hacia abajo y al reves, para no tapar los nombres de la foto
                lab.setAnchor((0.5, -0.4) if s.by > mid_y else (0.5, 1.4))
                lab.setPos(px, py)
        self.wp_dots.setData(spots)


class CalibrationDialog(QDialog):
    """No es modal: se hace clic en el mapa mientras esta abierta."""

    def __init__(self, map_widget, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Map calibration")
        self.map = map_widget
        self.points = []                     # (x_mm, y_mm, px, py)
        self.pending_px = None
        self.before = map_widget.calib
        root = QVBoxLayout(self)

        row = QHBoxLayout()
        self.unit = QComboBox()
        self.unit.addItems(UNITS)
        row.addWidget(QLabel("Units"))
        row.addWidget(self.unit)
        row.addStretch()
        root.addLayout(row)

        g1 = QGroupBox("Option 1: click 2 to 4 points")
        f = QVBoxLayout(g1)
        self.hint = QLabel()
        self.hint.setWordWrap(True)
        f.addWidget(self.hint)
        row = QHBoxLayout()
        self.known = QComboBox()
        self.known.addItem("Type x, y")
        self.known_xy = {n: (x, y) for n, x, y, _ in self.map.tracker.wps if n}
        self.known.addItems(list(self.known_xy))
        self.in_x, self.in_y = self._spin(), self._spin()
        self.add_btn = QPushButton("Add point")
        for w in (self.known, QLabel("x"), self.in_x, QLabel("y"), self.in_y, self.add_btn):
            row.addWidget(w)
        f.addLayout(row)
        self.table = QTableWidget(0, 4)
        self.table.setHorizontalHeaderLabels(["x (mm)", "y (mm)", "pixel x", "pixel y"])
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setMaximumHeight(150)
        f.addWidget(self.table)
        row = QHBoxLayout()
        clear, apply_pts = QPushButton("Clear points"), QPushButton("Apply points")
        row.addWidget(clear)
        row.addWidget(apply_pts)
        f.addLayout(row)
        root.addWidget(g1)

        g2 = QGroupBox("Option 2: coordinates of the photo edges")
        form = QFormLayout(g2)
        self.bounds = {k: self._spin() for k in ("x_min", "x_max", "y_min", "y_max")}
        for k, s in self.bounds.items():
            form.addRow(k, s)
        apply_b = QPushButton("Apply edges")
        form.addRow(apply_b)
        root.addWidget(g2)

        self.result = QLabel(f"Current: {self.map.calib.method}")
        self.result.setWordWrap(True)
        root.addWidget(self.result)
        row = QHBoxLayout()
        reset, cancel, save = QPushButton("Use default"), QPushButton("Cancel"), QPushButton("Save")
        for b in (reset, cancel, save):
            b.setAutoDefault(False)
            row.addWidget(b)
        root.addLayout(row)

        self._old_unit = self._factor()
        self._clear()
        self._fill_bounds()
        self.unit.currentTextChanged.connect(self._unit_changed)
        self.known.currentTextChanged.connect(self._pick_known)
        self.map.clicked_px.connect(self._map_clicked)
        self.add_btn.clicked.connect(self._add)
        clear.clicked.connect(self._clear)
        apply_pts.clicked.connect(self._apply_points)
        apply_b.clicked.connect(self._apply_bounds)
        reset.clicked.connect(lambda: self._apply(Calibration))
        cancel.clicked.connect(self.reject)
        save.clicked.connect(self._save)
        self.finished.connect(self._closed)

    @staticmethod
    def _spin():
        s = QDoubleSpinBox()
        s.setRange(-1e6, 1e6)
        s.setDecimals(3)
        return s

    def _factor(self):
        return UNITS[self.unit.currentText()]

    def _unit_changed(self):
        k = self._old_unit / self._factor()
        self._old_unit = self._factor()
        for s in (self.in_x, self.in_y, *self.bounds.values()):
            s.setValue(s.value() * k)

    def _fill_bounds(self):
        x0, y1 = self.map.calib.to_mm(0, 0)
        x1, y0 = self.map.calib.to_mm(self.map.img_w, self.map.img_h)
        for k, v in zip(("x_min", "x_max", "y_min", "y_max"), (x0, x1, y0, y1)):
            self.bounds[k].setValue(v / self._factor())

    def _pick_known(self, name):
        if name in self.known_xy:
            x, y = self.known_xy[name]
            self.in_x.setValue(x / self._factor())
            self.in_y.setValue(y / self._factor())

    def _draw(self):
        pts = [(p[2], p[3]) for p in self.points] + ([self.pending_px] if self.pending_px else [])
        self.map.calib_dots.setData([p[0] for p in pts], [p[1] for p in pts])

    def _map_clicked(self, px, py):
        if len(self.points) >= 4:
            self.hint.setText("There are 4 points already. Apply them or clear.")
            return
        self.pending_px = (px, py)
        self.add_btn.setEnabled(True)
        self.hint.setText(f"Pixel ({px:.0f}, {py:.0f}). Choose the waypoint or type its x, y, "
                          "then press Add point.")
        self._draw()

    def _add(self):
        k = self._factor()
        p = (self.in_x.value() * k, self.in_y.value() * k, *self.pending_px)
        self.points.append(p)
        r = self.table.rowCount()
        self.table.insertRow(r)
        for c, v in enumerate(p):
            self.table.setItem(r, c, QTableWidgetItem(f"{v:.1f}"))
        self.pending_px = None
        self.add_btn.setEnabled(False)
        self.hint.setText(f"{len(self.points)} point(s). Click the next one, or press Apply points.")
        self._draw()

    def _clear(self):
        self.points, self.pending_px = [], None
        self.table.setRowCount(0)
        self.add_btn.setEnabled(False)
        self.hint.setText("Click a known point on the map.")
        self._draw()

    def _apply(self, make):
        try:
            c = make()
        except (ValueError, np.linalg.LinAlgError) as ex:
            QMessageBox.warning(self, "Calibration", str(ex))
            return None
        self.map.set_calibration(c)
        self._fill_bounds()
        self.result.setText(f"Applied: {c.method}. Press Save to keep it.")
        return c

    def _apply_points(self):
        w, p = [q[:2] for q in self.points], [q[2:] for q in self.points]
        c = self._apply(lambda: Calibration.from_points(w, p))
        if c:
            self.result.setText(f"Applied: {c.method}, fit error {c.error_px(w, p):.1f} px. "
                                "Press Save to keep it.")

    def _apply_bounds(self):
        k = self._factor()
        b = [self.bounds[n].value() * k for n in ("x_min", "x_max", "y_min", "y_max")]
        self._apply(lambda: Calibration.from_bounds(*b, self.map.img_w, self.map.img_h))

    def _save(self):
        try:
            self.map.calib.save()
        except OSError as ex:
            QMessageBox.warning(self, "Calibration", str(ex))
            return
        self.accept()

    def _closed(self, code):
        if code != QDialog.DialogCode.Accepted:
            self.map.set_calibration(self.before)
        self.map.calib_dots.clear()
        self.map.clicked_px.disconnect(self._map_clicked)
