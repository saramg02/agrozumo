"""Pruebas sin hardware: python test_app.py [captura.png]"""
import json
import math
import os
import socket
import sys
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ.setdefault("QT_QPA_FONTDIR", r"C:\Windows\Fonts")

import main
import route
from map_widget import Calibration
from telemetry_worker import BadPacket, Deriver, Parser, SimAdapter


def bad(line):
    try:
        Parser().parse(line)
    except BadPacket:
        return True
    return False


def test_parser():
    p = Parser().parse
    d = p("TRAJ WORK t=1.20 x=-375 y=300 ang=90.5 e=-4 v=220 w=0.10")
    assert (d["state"], d["x"], d["e"], d["w"]) == ("WORK", -375, -4, 0.1)
    assert p("TRAJ t=1.20 x=-375 y=300 ang=90.5 e=-4 v=220 w=-0.10\r")["w"] == -0.1
    d = p('{"markers":[{"id":7,"x":1,"y":1,"angle":0},{"id":4,"x":-0.375,"y":0.159,"angle":90}]}')
    assert (d["x"], d["y"], d["ang"]) == (-375, 159, 90)
    assert p('{"markers":[{"id":14,"x":1,"y":1,"angle":0}]}') == {"no_marker": True}
    assert p("LPdata x=-0.375 m y=0.159 m angle=90.0 deg")["x"] == -375
    assert p("TONE field B received (mag=12.0, snr=9 dB)")["tone"] == 2
    assert p("TONE CAN TX OK field=1 seq=3 mag=50.0 snr=14 dB")["tone"] == 1
    assert p("G,123,50.1,2.0,900HZ,14.2,FIR")["tone"] == 1
    assert p("WAIT cam=OK x=-680 y=1040 mode=VARIABLE")["x"] == -680
    assert p("OFF TRACK in phase WORK, error=160 mm. Waiting for a tone")["state"] == "OFF_TRACK"
    assert p("MCP2515 OK (500 kbps, NORMAL)") is None
    assert p("BEEP_ZONE 3 x=100 y=-500") == {"irr": 3}
    # igual que lo arma la Pico (LocalPositioning.c, mandar_dashboard)
    d = p('{"seq":3,"t":12.50,"x":200,"y":-700,"ang":90.0,"state":"WORK","irr":2,"field":"B",'
          '"e":-3,"v":150,"w":0.020}')
    assert (d["irr"], d["field"], d["state"], d["w"]) == (2, "B", "WORK", 0.02)
    assert p('{"seq":4,"t":12.60}') == {"seq": 4, "t": 12.6} and bad('{"irr":7}')
    csv = "ZT,5,1.2,WORK,-375,300,90,-4,220,0.1,215,225,0,,"
    x = 0
    for b in csv.encode():
        x ^= b
    assert p(csv)["vr"] == 225 and p(f"{csv}*{x:02X}")["seq"] == 5
    assert bad(f"{csv}*{x ^ 1:02X}") and bad("TRAJ t=1.2 x=3") and bad('{"x": 1') and bad('{"x":1}')


def test_calibration():
    c = Calibration()
    px, py = c.to_px(-376, 1026)
    assert math.dist((px, py), (227.8, 243.8)) < 1
    assert math.dist(c.to_mm(px, py), (-376, 1026)) < 1e-6
    w = [(-376, 1026), (376, 139), (-278, 81), (364, 1056)]
    for n, tol in ((4, 1e-6), (3, 1e-6), (2, 15)):
        r = Calibration.from_points(w[:n], [c.to_px(*q) for q in w[:n]])
        assert math.dist(r.to_px(0, 500), c.to_px(0, 500)) < tol, n
    r = Calibration.from_bounds(-800, 800, -1500, 1500, 800, 1500)
    assert r.to_px(-800, 1500) == (0, 0) and r.to_px(800, -1500) == (800, 1500)
    try:
        Calibration.from_points([(0, 0), (1, 1), (2, 2)], [(0, 0), (1, 1), (2, 2)])
    except ValueError:
        return
    assert False, "puntos en linea no deben aceptarse"


def test_sim_lap():
    wps = route.load_waypoints()
    print("  waypoints.h igual a la copia:", wps == route.DEFAULT_WAYPOINTS)
    sim, ps, tr = SimAdapter(realtime=False, faults=False), Parser(), route.LapTracker(wps)
    sim.open()
    worst, phases = 0, []
    while phases.count("WAIT") < 2 and sim.t < 120:
        for line in sim.read_lines():
            p = ps.parse(line)
            if p and p.get("phase_start"):
                phases.append(p["state"])
            if p and "x" in p and p["state"] == "WORK":
                e = tr.update(p["x"], p["y"], p["t"])
                if e is not None:
                    worst = max(worst, abs(e))
                    assert abs(e - p["e"]) < 15, (e, p)
    assert phases == ["WAIT", "GO", "ALIGN", "WORK", "SETTLE", "RETURN", "RETURN", "WAIT"], phases
    times = [tr.reached[i] for i in range(14)]
    assert times == sorted(times)
    print(f"  vuelta simulada: {times[-1]:.1f} s, error lateral max {worst:.0f} mm")
    assert worst < 60


def test_irrigation():
    m = route.IrrigationMap()
    assert len(m.points) > 25
    def level(x, y):
        m.level = 0
        return m.update(x, y)
    side = route.GRAY_SIDE
    assert level(route.WHITE_X - 60, route.WHITE_Y + 60) == 1               # esquina clara
    assert level(route.WHITE_X - side + 80, route.WHITE_Y + side - 80) == 4  # esquina oscura
    sim, ps = SimAdapter(realtime=False, faults=False), Parser()
    sim.open()
    seen, field_a = set(), set()
    while sim.t < 200:
        for line in sim.read_lines():
            p = ps.parse(line)
            if p and "irr" in p and "x" in p:
                (seen if p["field"] == "B" else field_a).add(p["irr"])
    assert seen == {0, 1, 2, 3, 4} and field_a == {0}, (seen, field_a)


def test_deriver():
    d, p = Deriver(), None
    for i in range(20):                     # 200 mm/s en +y
        p = d.add(dict(x=0.0, y=20.0 * i, ang=90.0), 100 + 0.1 * i)
    assert abs(p["v"] - 200) < 1 and abs(p["w"]) < 1e-6 and "v" in p["calc"]
    # log de la vuelta rapida: llega todo junto pero se grafica con su t
    d = Deriver()
    pts = [d.add(dict(t=0.1 * i, x=0.0, y=0.0, v=0.0, w=0.0), 50.0)["pt"] for i in range(100)]
    assert abs(pts[-1] - pts[0] - 9.9) < 1e-6


def spin(app, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        app.processEvents()
        time.sleep(0.001)


def test_window(shot=None):
    app = main.setup_app()

    # UDP con el JSON de la camara, recorriendo P14 -> P1
    win = main.MainWindow("UDP", udp_port=50551)
    win.show()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    spin(app, 0.5)
    t0 = time.monotonic()
    sent, y = 0, 0.159
    while y < 1.035:                        # apenas pasando P1
        y = 0.159 + 0.35 * (time.monotonic() - t0)
        sent += 1
        m = [{"id": 4, "x": -0.375, "y": y, "angle": 90.0}]
        s.sendto(json.dumps({"markers": m}).encode(), ("127.0.0.1", 50551))
        spin(app, 0.05)
    s.sendto(b'{"markers":[{"id":4,"x"', ("127.0.0.1", 50551))
    s.sendto(b'{"markers":[]}', ("127.0.0.1", 50551))
    spin(app, 0.2)
    st = win.worker.stats
    assert (st.good, st.corrupt, st.no_marker) == (sent, 1, 1), vars(st)
    assert win.comm_badge.text() == "CONNECTED" and win.badge.text() == "FOLLOWING_WAYPOINT"
    assert 0 in win.tracker.reached and abs(win.last["v"] - 350) < 60, win.last
    spin(app, 0.8)
    assert win.comm_badge.text() == "STALE"

    # simulacion en vivo
    win.sim.setChecked(True)
    f0, t0 = win.frame, time.monotonic()
    spin(app, float(os.environ.get("SIM_SECONDS", "8")))
    st = win.worker.stats
    print(f"  ventana: {(win.frame - f0) / (time.monotonic() - t0):.0f} cuadros/s, "
          f"{st.rate_hz(time.monotonic()):.0f} paquetes/s, perdidos {st.dropped}, corruptos {st.corrupt}")
    assert st.good > 100 and win.log.count() >= 1
    if shot:
        win.grab().save(shot)
        win._open_calibration()
        spin(app, 0.3)
        win.calib_dialog.grab().save(shot.replace(".png", "_calib.png"))
        win.calib_dialog.reject()

    # puerto serial que no existe: reintenta sin tronar
    win.sim.setChecked(False)
    win.source.setCurrentText("Serial")
    win.serial_port.setEditText("COM250")
    win.connect_source()
    spin(app, 0.6)
    assert "COM250" in win.link_text.text() and win.comm_badge.text() == "DISCONNECTED"
    win.close()


if __name__ == "__main__":
    for f in (test_parser, test_calibration, test_sim_lap, test_irrigation, test_deriver):
        f()
        print("ok", f.__name__)
    test_window(sys.argv[1] if len(sys.argv) > 1 else None)
    print("ok test_window")
