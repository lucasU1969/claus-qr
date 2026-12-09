#!/usr/bin/env python3
"""Calibracion del navegador: las dos constantes de nav_ctrl_rpm (FSM.md).

    scripts/calibrar_nav.py avance --rpm 70 90 110   # NAV_RPM_POR_MPS
    scripts/calibrar_nav.py giro --base 90 --dif 20 40 60   # NAV_RPM_POR_RADPS
    scripts/calibrar_nav.py analizar datos/avance_20261209_101500.csv

avance: con el barco quieto y la proa hacia una pared a 3 m o mas, manda las
mismas RPM a los dos motores y mide con el sonar delantero cuanto se acerca.
La velocidad es la pendiente de la distancia en la parte estable; frena solo
al llegar a --parar m de la pared (o a los --tmax s). Despues de cada tramo
pide alejar el barco (con el joystick o a mano) y Enter para el siguiente.

giro: en aguas libres, manda base - dif/2 al motor A (izquierdo) y
base + dif/2 al B, y mide la velocidad de giro con la IMU. Las RPM de cada
motor tienen que quedar en el rango de la curva (50..128), por eso hay base.

Cada ensayo graba barco/telemetria en datos/<ensayo>_<fecha>.csv y al final
ajusta una recta por el origen y escribe los #define para config.h.

Opciones comunes: --broker (localhost), --prefix (barco), --datos.
Ctrl-C para todo: manda stop.

Necesita numpy y paho-mqtt (scripts/environment.yml):
    conda activate claus-qr
"""
import argparse
import csv
import json
import math
import os
import sys
import threading
import time
from datetime import datetime

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATOS = os.path.join(RAIZ, "datos")

CMD_PERIODO_S = 0.2      # el firmware para los motores si pasa 1 s sin comando
SONAR_FRENTE = 2         # FSM_SONAR_FRENTE en config.h
DESCARTE_S = 1.5         # arranque: el barco todavia acelera
COLS = ["t_s", "tramo", "cmd_a", "cmd_b", "rpm_a", "rpm_b", "df_m", "giro_dps"]


class Barco:
    """Manda comandos de motor en RC y junta barco/telemetria."""

    def __init__(self, broker, prefix):
        import paho.mqtt.client as mqtt

        self.prefix = prefix
        self.lock = threading.Lock()
        self.ultimo = None
        self.cmd = None
        self.conectado = threading.Event()
        self.c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        self.c.on_connect = self._on_connect
        self.c.on_message = self._on_message
        try:
            self.c.connect(broker, 1883, keepalive=10)
        except OSError as e:
            sys.exit(f"no se pudo conectar al broker {broker}: {e}")
        self.c.loop_start()
        if not self.conectado.wait(3):
            sys.exit(f"el broker {broker} no respondio")
        threading.Thread(target=self._repetir, daemon=True).start()
        # Los comandos de motor solo se aplican en RC (FSM.md).
        self.c.publish(f"{prefix}/fsm/cmd", '{"orden":"rc"}', qos=1)

    def _on_connect(self, c, userdata, flags, rc, props=None):
        c.subscribe(f"{self.prefix}/telemetria")
        self.conectado.set()

    def _on_message(self, c, userdata, msg):
        try:
            d = json.loads(msg.payload)
        except ValueError:
            return
        with self.lock:
            self.ultimo = (time.monotonic(), d)

    def _repetir(self):
        while True:
            time.sleep(CMD_PERIODO_S)
            cmd = self.cmd
            if cmd is not None:
                self.c.publish(f"{self.prefix}/motor/cmd", json.dumps(cmd))

    def comandar(self, a, b):
        self.cmd = {"rpm_a": a, "rpm_b": b}
        self.c.publish(f"{self.prefix}/motor/cmd", json.dumps(self.cmd))

    def parar(self):
        self.cmd = None
        self.c.publish(f"{self.prefix}/motor/cmd", '{"stop":true}', qos=1)

    def telemetria(self):
        with self.lock:
            return self.ultimo


def fila(t, tramo, a, b, d):
    """Una fila del CSV a partir de un mensaje de telemetria."""
    def rpm(m):
        v = d.get("motor", {}).get(m, {}).get("rpm")
        return math.nan if v is None else float(v)
    df = math.nan
    for s in d.get("sonar", []):
        if s.get("id") == SONAR_FRENTE and s.get("estado") == "ok":
            df = s["mm"] / 1000.0
    g = d.get("imu", {}).get("giro_dps")
    return [t, tramo, a, b, rpm("a"), rpm("b"), df,
            math.nan if g is None else float(g)]


def correr_tramo(barco, tramo, a, b, filas, tmax, parar_m=None):
    """Manda (a, b) y graba hasta tmax s, o hasta tener la pared a parar_m."""
    barco.comandar(a, b)
    t0 = time.monotonic()
    visto = None
    try:
        while time.monotonic() - t0 < tmax:
            time.sleep(0.02)
            u = barco.telemetria()
            if u is None or u[0] == visto:
                continue
            visto = u[0]
            f = fila(u[0] - t0, tramo, a, b, u[1])
            filas.append(f)
            if parar_m is not None and f[6] < parar_m:
                break
    finally:
        barco.parar()


def guardar(filas, ensayo, carpeta):
    os.makedirs(carpeta, exist_ok=True)
    ruta = os.path.join(carpeta, f"{ensayo}_{datetime.now():%Y%m%d_%H%M%S}.csv")
    with open(ruta, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(COLS)
        w.writerows(filas)
    print(f"-> {ruta}")
    return ruta


def media(v):
    """Media sin los NaN; NaN si no queda nada (motor sin encoder)."""
    v = v[np.isfinite(v)]
    return float(np.mean(v)) if len(v) else math.nan


def recta_origen(x, y):
    """Pendiente de y = k x por cuadrados minimos, y el residuo relativo."""
    x, y = np.asarray(x), np.asarray(y)
    k = float(x @ y / (x @ x))
    r = float(np.sqrt(np.mean((y - k * x) ** 2)) / max(np.mean(np.abs(y)), 1e-9))
    return k, r


def analizar_avance(datos):
    puntos = []
    for tramo in sorted(set(datos[:, 1])):
        d = datos[(datos[:, 1] == tramo) & (datos[:, 0] > DESCARTE_S)]
        d = d[np.isfinite(d[:, 6])]
        if len(d) < 10:
            print(f"tramo {tramo:.0f}: pocas mediciones del sonar, se ignora")
            continue
        v = -np.polyfit(d[:, 0], d[:, 6], 1)[0]           # m/s hacia la pared
        rpm = media((d[:, 4] + d[:, 5]) / 2)
        if not np.isfinite(rpm):                    # sin encoders: lo pedido
            rpm = media((d[:, 2] + d[:, 3]) / 2)
        print(f"tramo {tramo:.0f}: {rpm:6.1f} RPM -> {v:.3f} m/s")
        if v > 0.02:
            puntos.append((v, rpm))
    if not puntos:
        sys.exit("no hay tramos utiles")
    k, r = recta_origen([p[0] for p in puntos], [p[1] for p in puntos])
    print(f"\n#define NAV_RPM_POR_MPS        {k:.1f}f   // residuo {100 * r:.0f} %")


def analizar_giro(datos):
    puntos = []
    for tramo in sorted(set(datos[:, 1])):
        d = datos[(datos[:, 1] == tramo) & (datos[:, 0] > DESCARTE_S)]
        d = d[np.isfinite(d[:, 7])]
        if len(d) < 10:
            print(f"tramo {tramo:.0f}: pocas mediciones de la IMU, se ignora")
            continue
        w = -math.radians(float(np.median(d[:, 7])))       # rad/s, a babor > 0
        dif = media(d[:, 5] - d[:, 4])
        if not np.isfinite(dif):
            dif = media(d[:, 3] - d[:, 2])
        print(f"tramo {tramo:.0f}: B - A = {dif:6.1f} RPM -> {w:+.3f} rad/s")
        if abs(w) > 0.02:
            puntos.append((w, dif))
    if not puntos:
        sys.exit("no hay tramos utiles")
    k, r = recta_origen([p[0] for p in puntos], [p[1] for p in puntos])
    print(f"\n#define NAV_RPM_POR_RADPS      {k:.1f}f   // residuo {100 * r:.0f} %")


def analizar(ruta):
    with open(ruta) as fh:
        filas = list(csv.reader(fh))[1:]
    datos = np.array([[float(v) for v in f] for f in filas])
    if os.path.basename(ruta).startswith("avance"):
        analizar_avance(datos)
    else:
        analizar_giro(datos)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--broker", default="localhost")
    ap.add_argument("--prefix", default="barco")
    ap.add_argument("--datos", default=DATOS)
    sub = ap.add_subparsers(dest="ensayo", required=True)
    p = sub.add_parser("avance")
    p.add_argument("--rpm", type=float, nargs="+", default=[70, 90, 110])
    p.add_argument("--parar", type=float, default=0.8, help="m a la pared")
    p.add_argument("--tmax", type=float, default=15.0)
    p = sub.add_parser("giro")
    p.add_argument("--base", type=float, default=90.0)
    p.add_argument("--dif", type=float, nargs="+", default=[20, 40, 60])
    p.add_argument("--tmax", type=float, default=8.0)
    p = sub.add_parser("analizar")
    p.add_argument("csv")
    a = ap.parse_args()

    if a.ensayo == "analizar":
        analizar(a.csv)
        return

    barco = Barco(a.broker, a.prefix)
    filas = []
    try:
        if a.ensayo == "avance":
            for i, rpm in enumerate(a.rpm):
                input(f"tramo {i}: {rpm:.0f} RPM. Proa a la pared (>= 3 m), Enter...")
                correr_tramo(barco, i, rpm, rpm, filas, a.tmax, a.parar)
        else:
            for i, dif in enumerate(a.dif):
                for sentido in (1, -1):         # a babor y a estribor
                    k = 2 * i + (sentido < 0)
                    d = sentido * dif
                    input(f"tramo {k}: B - A = {d:+.0f} RPM. Aguas libres, Enter...")
                    correr_tramo(barco, k, a.base - d / 2, a.base + d / 2,
                                 filas, a.tmax)
    except KeyboardInterrupt:
        print("\ninterrumpido")
    finally:
        barco.parar()
    if not filas:
        sys.exit("no se grabo nada")
    analizar(guardar(filas, a.ensayo, a.datos))


if __name__ == "__main__":
    main()
