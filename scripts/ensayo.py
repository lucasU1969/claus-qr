#!/usr/bin/env python3
"""Ensayos de los motores con el registro a 100 Hz (barco/motor/log).

Cada ensayo manda la secuencia de setpoints, graba el registro en
datos/<ensayo>_<fecha>.csv (con un .json al lado: parametros y ganancias) y
lo analiza. Un CSV grabado se puede volver a analizar con `analizar`.

    scripts/ensayo.py signo                      # sentido de giro y encoders
    scripts/ensayo.py curva                      # barrido duty -> RPM
    scripts/ensayo.py escalon                    # identificar K y tau
    scripts/ensayo.py lazo --kp 0.3 --ki 2       # escalones con el lazo cerrado
    scripts/ensayo.py analizar datos/escalon_20261209_101500.csv

Opciones comunes: --broker (localhost), --prefix (barco), --datos (carpeta de
salida), --mostrar (abre los graficos ademas de guardarlos); y en cada
ensayo, --motores (ab, a o b: el otro queda en 0) y --espera (s por paso).
Ctrl-C para todo: manda stop y apaga el registro.

Necesita numpy, matplotlib y paho-mqtt (scripts/environment.yml):
    conda activate claus-qr
"""
import argparse
import csv
import json
import math
import os
import re
import sys
import threading
import time
from datetime import datetime

import numpy as np
import matplotlib

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATOS = os.path.join(RAIZ, "datos")
CALIBRACION_H = os.path.join(RAIZ, "esp32", "include", "motor_calibration.h")

MOTORES = "ab"
# Orden de los valores de cada motor en barco/motor/log (COMMS.md).
CAMPOS = ["tgt", "ref", "rm", "rpm", "duty", "ff", "i", "lazo"]
COLS = ["t_ms", "seq"] + [f"{c}_{m}" for m in MOTORES for c in CAMPOS]
LAZO_CERRADO = 1

CMD_PERIODO_S = 0.2      # el firmware para los motores si pasa 1 s sin comando
UMBRAL_GIRO_RPM = 5.0    # por debajo, el motor se considera quieto


# ---------------------------------------------------------------- conexion

class Barco:
    """Manda comandos y ajustes, y junta barco/motor/log y barco/motor/state."""

    def __init__(self, broker, prefix):
        import paho.mqtt.client as mqtt

        self.prefix = prefix
        self.lock = threading.Lock()
        self.filas = []
        self.grabando = False
        self.proximo_seq = None
        self.perdidas = 0
        self.estado = None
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
        # Los comandos de motor solo se aplican en RC (FSM.md). Si el barco
        # esta en SAFE hace falta {"orden":"reset"} antes.
        self.c.publish(f"{prefix}/fsm/cmd", '{"orden":"rc"}', qos=1)

    def topic(self, sub):
        return f"{self.prefix}/motor/{sub}"

    def _on_connect(self, c, userdata, flags, rc, props=None):
        c.subscribe([(self.topic("log"), 0), (self.topic("state"), 0)])
        self.conectado.set()

    def _on_message(self, c, userdata, msg):
        try:
            d = json.loads(msg.payload)
        except ValueError:
            return
        if msg.topic == self.topic("state"):
            with self.lock:
                self.estado = d
        elif msg.topic == self.topic("log"):
            self._muestras(d)

    def _muestras(self, d):
        try:
            seq, muestras = int(d["seq"]), d["s"]
        except (KeyError, TypeError, ValueError):
            return
        with self.lock:
            if not self.grabando:
                return
            if self.proximo_seq is not None and seq > self.proximo_seq:
                self.perdidas += seq - self.proximo_seq
            for k, s in enumerate(muestras):
                if len(s) != len(COLS) - 1:
                    continue
                vals = [math.nan if v is None else float(v) for v in s[1:]]
                self.filas.append([float(s[0]), float(seq + k)] + vals)
            self.proximo_seq = seq + len(muestras)

    def _repetir(self):
        while True:
            time.sleep(CMD_PERIODO_S)
            cmd = self.cmd
            if cmd is not None:
                self.c.publish(self.topic("cmd"), json.dumps(cmd))

    def comandar(self, modo, a, b):
        self.cmd = {f"{modo}_a": a, f"{modo}_b": b}
        self.c.publish(self.topic("cmd"), json.dumps(self.cmd))

    def parar(self):
        self.cmd = None
        self.c.publish(self.topic("cmd"), '{"stop":true}', qos=1)

    def ajustar(self, **campos):
        self.c.publish(self.topic("tune"), json.dumps(campos), qos=1)

    def ultimo_estado(self, espera_s=3.0):
        fin = time.monotonic() + espera_s
        while time.monotonic() < fin:
            with self.lock:
                if self.estado is not None:
                    return self.estado
            time.sleep(0.05)
        sys.exit(f"no llega {self.topic('state')}: el ESP32 no esta "
                 "conectado al broker")

    def esperar_ajuste(self, campos, espera_s=2.0):
        """Espera a que barco/motor/state muestre el ajuste pedido."""
        fin = time.monotonic() + espera_s
        while time.monotonic() < fin:
            with self.lock:
                pi = (self.estado or {}).get("pi")
            if pi is not None and all(ajuste_coincide(pi, k, v)
                                      for k, v in campos.items()):
                return pi
            time.sleep(0.05)
        sys.exit("el ESP32 no confirmo el ajuste "
                 f"{json.dumps(campos)} (firmware sin barco/motor/tune?)")

    def grabar(self):
        with self.lock:
            self.filas, self.perdidas, self.proximo_seq = [], 0, None
            self.grabando = True
        self.ajustar(log=True)
        fin = time.monotonic() + 3.0
        while time.monotonic() < fin:
            with self.lock:
                if self.filas:
                    return
            time.sleep(0.05)
        sys.exit(f"no llegan muestras de {self.topic('log')} (firmware sin el "
                 "registro a 100 Hz?)")

    def terminar(self):
        self.parar()
        self.ajustar(log=False)
        time.sleep(0.3)   # que lleguen las ultimas muestras
        with self.lock:
            self.grabando = False
            return list(self.filas), self.perdidas


def ajuste_coincide(pi, k, v):
    if k == "lazo":
        return pi.get("lazo_pedido") == v
    if k not in pi:
        return False
    if isinstance(v, bool):
        return pi[k] == v
    return abs(float(pi[k]) - float(v)) <= 1e-3 * max(1.0, abs(float(v)))


def revisar_encoders(estado, motores):
    for m in motores:
        enc = estado.get(m, {}).get("enc")
        if enc != "ok":
            print(f"ATENCION: el encoder del motor {m.upper()} esta "
                  f"'{enc}' (ver 'Prueba de encoders' en el README)")


def correr(barco, pasos):
    """pasos: (modo, valor_a, valor_b, segundos). Imprime el avance."""
    total = sum(p[3] for p in pasos)
    hecho = 0.0
    for modo, a, b, seg in pasos:
        print(f"  [{hecho:5.1f}/{total:.0f} s] {modo} a={a:g} b={b:g} "
              f"durante {seg:g} s", flush=True)
        barco.comandar(modo, a, b)
        time.sleep(seg)
        hecho += seg


def valores(motores, m, v):
    return v if m in motores else 0.0


# ---------------------------------------------------------------- archivos

def guardar(carpeta, tipo, filas, perdidas, meta):
    os.makedirs(carpeta, exist_ok=True)
    base = os.path.join(carpeta, f"{tipo}_{datetime.now():%Y%m%d_%H%M%S}")
    with open(base + ".csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLS)
        for fila in filas:
            w.writerow(["" if math.isnan(v) else f"{v:g}" for v in fila])
    meta = dict(meta, tipo=tipo, muestras=len(filas), perdidas=perdidas,
                fecha=datetime.now().isoformat(timespec="seconds"))
    with open(base + ".json", "w") as f:
        json.dump(meta, f, indent=2)
    print(f"\ngrabado: {os.path.relpath(base)}.csv "
          f"({len(filas)} muestras, {perdidas} perdidas)")
    if filas and perdidas > 0.02 * (len(filas) + perdidas):
        print("ATENCION: se perdio mas del 2 % de las muestras (WiFi?)")
    return base


def cargar(path):
    with open(path, newline="") as f:
        r = csv.DictReader(f)
        cols = {c: [] for c in r.fieldnames}
        for fila in r:
            for c in cols:
                v = fila[c]
                cols[c].append(float(v) if v != "" else math.nan)
    d = {c: np.array(v) for c, v in cols.items()}
    meta = {}
    base = os.path.splitext(path)[0]
    if os.path.exists(base + ".json"):
        with open(base + ".json") as f:
            meta = json.load(f)
    if "tipo" not in meta:
        meta["tipo"] = os.path.basename(base).split("_")[0]
    return d, meta, base


def a_columnas(filas):
    arr = np.array(filas, dtype=float).reshape(-1, len(COLS))
    return {c: arr[:, k] for k, c in enumerate(COLS)}


# ---------------------------------------------------------------- analisis

def tiempo(d):
    return (d["t_ms"] - d["t_ms"][0]) / 1000.0


def segmentos(tgt):
    """[(i0, i1, valor)]: tramos con el mismo setpoint (i1 excluido)."""
    if len(tgt) == 0:
        return []
    cambios = np.flatnonzero(np.abs(np.diff(tgt)) > 1e-6) + 1
    bordes = np.concatenate(([0], cambios, [len(tgt)]))
    return [(int(bordes[k]), int(bordes[k + 1]), float(tgt[bordes[k]]))
            for k in range(len(bordes) - 1)]


def media_valida(x):
    x = x[np.isfinite(x)]
    return float(np.mean(x)) if len(x) else math.nan


def final(i0, i1, frac):
    """Indices del ultimo `frac` del tramo."""
    return slice(i1 - max(1, int((i1 - i0) * frac)), i1)


def figura(base, mostrar, nombre, fig):
    fig.tight_layout()
    path = f"{base}.png"
    fig.savefig(path, dpi=110)
    print(f"grafico: {os.path.relpath(path)}")
    if not mostrar:
        import matplotlib.pyplot as plt
        plt.close(fig)


def motores_usados(d):
    return [m for m in MOTORES if np.any(np.abs(d[f"tgt_{m}"]) > 1e-6)]


# --- signo

def analizar_signo(d, meta, base, mostrar):
    import matplotlib.pyplot as plt
    print("\nSentido de giro y encoders (duty positivo en un motor, el otro "
          "quieto):")
    ok = True
    for m in motores_usados(d):
        otro = "b" if m == "a" else "a"
        for i0, i1, v in segmentos(d[f"tgt_{m}"]):
            if v == 0.0:
                continue
            s = final(i0, i1, 0.5)
            rpm = d[f"rpm_{m}"][s]
            validas = np.mean(np.isfinite(rpm))
            r_m = media_valida(rpm)
            r_o = media_valida(d[f"rpm_{otro}"][s])
            M, O = m.upper(), otro.upper()
            print(f"  motor {M}, duty {v:+.0f} %: rpm {M} = {r_m:+.1f}, "
                  f"rpm {O} = {r_o:+.1f}")
            if validas < 0.5:
                print(f"    MAL: el encoder {M} no da datos validos")
                ok = False
            elif abs(r_m) < UMBRAL_GIRO_RPM and abs(r_o) >= UMBRAL_GIRO_RPM:
                print(f"    MAL: se movio el encoder {O} y no el {M}: los "
                      "encoders estan cruzados (o los motores)")
                ok = False
            elif abs(r_m) < UMBRAL_GIRO_RPM:
                print(f"    MAL: el motor {M} no gira (duty por debajo del "
                      "arranque? puente H? correr con --duty mas alto)")
                ok = False
            elif math.copysign(1, r_m) != math.copysign(1, v):
                print(f"    MAL: signo invertido: cambiar ENC_{M}_SIGN en "
                      "config.h")
                ok = False
            elif abs(r_o) >= UMBRAL_GIRO_RPM:
                print(f"    RARO: el encoder {O} tambien marca giro (el otro "
                      "motor se movio con el agua?)")
            else:
                print("    OK")
    if ok:
        print("Encoders OK.")
    print("Ademas, a ojo: con duty positivo cada motor tiene que empujar el "
          "barco hacia adelante. Si no, cambiar MOTOR_x_SIGN y repetir este "
          "ensayo (el signo del encoder tambien se invierte).")

    t = tiempo(d)
    fig, ax = plt.subplots(2, 1, sharex=True, figsize=(9, 5))
    for k, m in enumerate(MOTORES):
        ax[k].plot(t, d[f"duty_{m}"], label="duty %")
        ax[k].plot(t, d[f"rpm_{m}"], label="rpm")
        ax[k].set_ylabel(f"motor {m.upper()}")
        ax[k].grid(True)
        ax[k].legend(loc="upper right")
    ax[-1].set_xlabel("t (s)")
    figura(base, mostrar, "signo", fig)


# --- curva

def curva_actual(motor):
    """Puntos (rpm, duty) de motor_calibration.h, o [] si no se puede leer."""
    try:
        with open(CALIBRACION_H) as f:
            txt = f.read()
    except OSError:
        return []
    bloque = re.search(rf"CURVE_{motor.upper()}_POINTS\[\]\s*=\s*\{{(.*?)\}};",
                       txt, re.S)
    if not bloque:
        return []
    return [(float(r), float(u)) for r, u in re.findall(
        r"\{\s*([\d.]+)f?\s*,\s*([\d.]+)f?\s*\}", bloque.group(1))]


def analizar_curva(d, meta, base, mostrar):
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(7, 5))
    for m in motores_usados(d):
        M = m.upper()
        puntos = []
        for i0, i1, v in segmentos(d[f"tgt_{m}"]):
            if v == 0.0:
                continue
            s = final(i0, i1, 0.4)
            rpm = np.abs(d[f"rpm_{m}"][s])
            duty = np.abs(d[f"duty_{m}"][s])
            puntos.append((media_valida(duty), media_valida(rpm),
                           float(np.nanstd(rpm)) if np.any(np.isfinite(rpm))
                           else math.nan))
        print(f"\nMotor {M}: duty % -> rpm (media y desvio del final de cada "
              "escalon)")
        for u, r, sd in puntos:
            print(f"  {u:6.1f} -> {r:7.1f} +- {sd:4.1f}")

        # Desde el arranque, y solo puntos con rpm creciente (la curva tiene
        # que ser monotona).
        curva = []
        for u, r, _ in puntos:
            if not (math.isfinite(r) and r >= UMBRAL_GIRO_RPM):
                continue
            if curva and r <= curva[-1][0] + 0.5:
                print(f"  (salteo {u:.0f} %: no sube la rpm)")
                continue
            curva.append((r, u))
        if curva:
            print(f"  arranque: {curva[0][1]:.0f} % de duty "
                  f"({curva[0][0]:.1f} rpm)")
            print(f"\nPara motor_calibration.h (motor {M}, medida "
                  f"{meta.get('fecha', '')[:10]}):")
            print(f"static const curve_point_t CURVE_{M}_POINTS[] = {{")
            print("    // { rpm, duty_pct }")
            for r, u in curva:
                print(f"    {{ {r:6.1f}f, {u:6.1f}f }},")
            print("};")
        else:
            print("  el motor no giro en ningun escalon")

        p = np.array([(u, r) for u, r, _ in puntos])
        if len(p):
            ax.plot(p[:, 0], p[:, 1], "o-", label=f"{M} medida")
        vieja = curva_actual(m)
        if vieja:
            v = np.array(vieja)
            ax.plot(v[:, 1], v[:, 0], "--", label=f"{M} en el firmware")
    ax.set_xlabel("duty (%)")
    ax.set_ylabel("rpm")
    ax.grid(True)
    ax.legend()
    figura(base, mostrar, "curva", fig)


# --- escalon

def filtrar(t, u, tau):
    """Primer orden con tau (s), con el dt real de cada muestra."""
    x = np.empty_like(u)
    x[0] = u[0]
    a = 1.0 - np.exp(-np.diff(t) / tau)
    for k in range(1, len(u)):
        x[k] = x[k - 1] + (u[k] - x[k - 1]) * a[k - 1]
    return x


def modelo(t, u, K, tau, d, c):
    """Salida del modelo: c + K * (u retrasada d y filtrada con tau)."""
    return c + K * filtrar(t, np.interp(t - d, t, u, left=u[0]), tau)


def ajustar_fopdt(t, u, y):
    """y ~ modelo(t, u, K, tau, d, c). Devuelve K, tau, d, R2, c.

    Usa el duty realmente aplicado (con la rampa), no un escalon ideal.
    """
    ok = np.isfinite(y)
    if ok.sum() < 20 or np.ptp(u) < 1.0:
        return None
    mejor = None
    for d in np.arange(0.0, 0.205, 0.01):
        ud = np.interp(t - d, t, u, left=u[0])
        for tau in np.geomspace(0.02, 1.5, 70):
            x = filtrar(t, ud, tau)
            A = np.column_stack([np.ones(ok.sum()), x[ok]])
            coef, *_ = np.linalg.lstsq(A, y[ok], rcond=None)
            sse = float(np.sum((A @ coef - y[ok]) ** 2))
            if mejor is None or sse < mejor[0]:
                mejor = (sse, coef[1], tau, d, coef[0])
    sse, K, tau, d, c = mejor
    sst = float(np.sum((y[ok] - y[ok].mean()) ** 2))
    return K, tau, d, 1.0 - sse / sst if sst > 0 else math.nan, c


def ganancias(K, tau, d, factor_lambda):
    """Sintonia lambda / SIMC: lazo cerrado de constante de tiempo lambda."""
    lam = factor_lambda * tau
    kp = tau / (K * (lam + d))
    ti = min(tau, 4.0 * (lam + d))
    return kp, kp / ti


def analizar_escalon(d, meta, base, mostrar):
    import matplotlib.pyplot as plt
    t = tiempo(d)
    factor = float(meta.get("args", {}).get("lambda", 1.0))
    res = {}
    fig, ax = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
    for k, m in enumerate(MOTORES):
        M = m.upper()
        tgt, duty, rpm = d[f"tgt_{m}"], d[f"duty_{m}"], d[f"rpm_{m}"]
        if m not in motores_usados(d):
            continue
        seg = segmentos(tgt)
        print(f"\nMotor {M}: modelo de primer orden por escalon "
              "(K en rpm por % de duty)")
        ax[k].plot(t, rpm, label="rpm medida")
        ax[k].plot(t, duty, label="duty %", alpha=0.6)
        fits = []
        for j in range(1, len(seg)):
            (p0, p1, va), (i0, i1, vb) = seg[j - 1], seg[j]
            # Solo escalones entre dos duty con el motor girando: desde 0 hay
            # zona muerta y no es lineal.
            if va == 0.0 or vb == 0.0:
                continue
            desde = max(p0, i0 - int(0.3 / 0.01))
            s = slice(desde, i1)
            sg = math.copysign(1, vb)
            f = ajustar_fopdt(t[s], sg * duty[s], sg * rpm[s])
            if f is None:
                continue
            K, tau, dd, r2, c = f
            fits.append(f)
            print(f"  {va:+.0f} -> {vb:+.0f} %:  K = {K:5.2f}  "
                  f"tau = {tau * 1000:4.0f} ms  retardo = {dd * 1000:3.0f} ms"
                  f"  R2 = {r2:.3f}")
            ax[k].plot(t[s], sg * modelo(t[s], sg * duty[s], K, tau, dd, c),
                       "k--", lw=1.2, label="modelo" if len(fits) == 1 else None)
        ax[k].set_ylabel(f"motor {M}")
        ax[k].grid(True)
        ax[k].legend(loc="upper right")
        if not fits:
            print("  sin escalones utiles")
            continue
        malos = [f for f in fits if not (f[3] >= 0.8)]
        if malos:
            print(f"  ATENCION: {len(malos)} ajuste(s) con R2 < 0.8 (ruido, "
                  "olas, o el motor no se comporta como primer orden)")
        K, tau, dd = (float(np.median([f[i] for f in fits])) for i in range(3))
        kp, ki = ganancias(K, tau, dd, factor)
        res[m] = (K, tau, dd, kp, ki)
        print(f"  mediana: K = {K:.2f} rpm/%, tau = {tau * 1000:.0f} ms, "
              f"retardo = {dd * 1000:.0f} ms")
        print(f"  ganancias (lambda = {factor:g} tau): kp = {kp:.3f}, "
              f"ki = {ki:.3f}")
    ax[-1].set_xlabel("t (s)")
    figura(base, mostrar, "escalon", fig)

    if res:
        # Una sola ganancia para los dos (config.h): la del motor que pide
        # menos, que es la que no hace oscilar a ninguno.
        kp = min(r[3] for r in res.values())
        ki = min(r[4] for r in res.values())
        tau_ms = float(np.mean([r[1] for r in res.values()])) * 1000
        print("\nSugerido para los dos motores (el mas conservador):")
        print(f"  probar:    scripts/ensayo.py lazo --kp {kp:.3f} --ki "
              f"{ki:.3f} --tau-ref {tau_ms:.0f}")
        print(f"  config.h:  SPEED_KP {kp:.3f}f, SPEED_KI {ki:.3f}f, "
              f"SPEED_REF_TAU_MS {tau_ms:.0f}.0f")
        print("Para un lazo mas rapido, --lambda 0.7 al analizar (mas "
              "agresivo); mas lento y robusto, --lambda 1.5.")


# --- lazo

def analizar_lazo(d, meta, base, mostrar):
    import matplotlib.pyplot as plt
    t = tiempo(d)
    pi = meta.get("pi", {})
    i_max = float(pi.get("i_max", 25.0))
    print(f"\nGanancias del ensayo: kp = {pi.get('kp')}, ki = {pi.get('ki')}, "
          f"i_max = {pi.get('i_max')}, tau_ref = {pi.get('tau_ref_ms')} ms")
    fig, ax = plt.subplots(3, 2, sharex=True, figsize=(12, 7))
    diagnosticos = set()
    for k, m in enumerate(MOTORES):
        tgt, rm, rpm = d[f"tgt_{m}"], d[f"rm_{m}"], d[f"rpm_{m}"]
        duty, ff, ii, lazo = (d[f"duty_{m}"], d[f"ff_{m}"], d[f"i_{m}"],
                              d[f"lazo_{m}"])
        a = ax[:, k]
        a[0].plot(t, tgt, "k:", label="target")
        a[0].plot(t, d[f"ref_{m}"], label="ref (rampa)")
        a[0].plot(t, rm, label="rm (modelo)")
        a[0].plot(t, rpm, label="rpm medida")
        a[0].set_title(f"motor {m.upper()}")
        a[1].plot(t, rm - rpm, label="rm - rpm (error del PI)")
        a[2].plot(t, duty, label="duty")
        a[2].plot(t, ff, label="ff (curva)")
        a[2].plot(t, ii, label="integrador")
        for x in a:
            x.grid(True)
            x.legend(loc="upper right", fontsize=8)
        if m not in motores_usados(d):
            continue

        print(f"\nMotor {m.upper()}:")
        print("   escalon     sobrepico  establec.  error final  "
              "seguim. rms  saturado")
        seg = segmentos(tgt)
        for j, (i0, i1, r) in enumerate(seg):
            if r == 0.0:
                continue
            prev = seg[j - 1][2] if j else 0.0
            sg = math.copysign(1, r)
            y = sg * rpm[i0:i1]
            R, P = abs(r), sg * prev
            paso = abs(R - P) or R
            if R > P:
                pico = (np.nanmax(y) - R) / paso if np.any(np.isfinite(y)) \
                    else math.nan
            else:
                pico = (R - np.nanmin(y)) / paso if np.any(np.isfinite(y)) \
                    else math.nan
            pico = max(0.0, pico)
            banda = max(0.05 * R, 3.0)
            fuera = np.flatnonzero(~(np.abs(y - R) <= banda))
            tt = t[i0:i1] - t[i0]
            if len(fuera) == 0:
                est = "0.00 s"
            elif fuera[-1] >= len(y) - 1:
                est = "no llega"
            else:
                est = f"{tt[fuera[-1] + 1]:.2f} s"
            ult = (t[i0:i1] >= t[i1 - 1] - 1.0)
            err = media_valida(R - y[ult])
            seg_rms = math.sqrt(np.nanmean((rm[i0:i1] - rpm[i0:i1]) ** 2))
            sat = np.mean((np.abs(duty[i0:i1]) >= 99.5)
                          | (np.abs(ii[i0:i1]) >= 0.99 * i_max)) * 100
            abierto = np.any(lazo[i0:i1] != LAZO_CERRADO)
            print(f"  {P:5.0f}->{R:<5.0f} {pico * 100:7.1f} %  {est:>9}  "
                  f"{err:+8.1f} rpm  {seg_rms:8.1f} rpm  {sat:5.0f} %"
                  + ("   (el lazo se abrio!)" if abierto else ""))

            # Diagnostico grueso.
            if abierto:
                diagnosticos.add("El lazo se abrio durante el ensayo: mirar "
                                 "'enc' y 'trabado' en barco/motor/state.")
            if sat > 20:
                diagnosticos.add("Mucho tiempo saturado (duty al 100 % o "
                                 "integrador en i_max): pedir menos rpm o "
                                 "recalibrar la curva.")
            cruces = oscilaciones(rm[i0:i1] - rpm[i0:i1], banda)
            if pico > 0.15 or cruces >= 4:
                diagnosticos.add("Sobrepico u oscilacion: bajar kp (y ki).")
            elif est == "no llega" or abs(err) > banda:
                diagnosticos.add("No llega al setpoint: subir ki (o mirar si "
                                 "satura).")
            elif seg_rms > 0.1 * R and pico < 0.03:
                diagnosticos.add("Sigue al modelo con retraso: subir kp, o "
                                 "subir --tau-ref si el motor es mas lento.")
    for x in ax[-1]:
        x.set_xlabel("t (s)")
    figura(base, mostrar, "lazo", fig)
    print()
    for dg in sorted(diagnosticos) or ["Sin problemas evidentes."]:
        print("* " + dg)


def oscilaciones(e, banda):
    """Cambios de signo del error que salen de +-banda (el ruido no cuenta)."""
    e = e[np.isfinite(e)]
    signo, cambios = 0, 0
    for v in e:
        s = 1 if v > banda else -1 if v < -banda else 0
        if s and signo and s != signo:
            cambios += 1
        if s:
            signo = s
    return cambios


ANALISIS = {"signo": analizar_signo, "curva": analizar_curva,
            "escalon": analizar_escalon, "lazo": analizar_lazo}


# ---------------------------------------------------------------- ensayos

def ensayo(args, tipo, preparar, pasos, extra_meta=None):
    barco = Barco(args.broker, args.prefix)
    estado = barco.ultimo_estado()
    revisar_encoders(estado, args.motores)
    meta = {"args": vars(args).copy()}
    meta["args"].pop("func", None)
    filas, perdidas = [], 0
    try:
        if preparar:
            preparar(barco)
        meta["pi"] = barco.ultimo_estado().get("pi", {})
        barco.grabar()
        correr(barco, pasos)
        barco.comandar(pasos[-1][0], 0.0, 0.0)
        time.sleep(1.0)
    except KeyboardInterrupt:
        print("\ninterrumpido: motores parados")
    finally:
        filas, perdidas = barco.terminar()
    if extra_meta:
        meta.update(extra_meta)
    if not filas:
        sys.exit("no se grabo nada")
    base = guardar(args.datos, tipo, filas, perdidas, meta)
    d = a_columnas(filas)
    meta = cargar(base + ".csv")[1]
    ANALISIS[tipo](d, meta, base, args.mostrar)


def cmd_signo(args):
    pasos = [("duty", 0.0, 0.0, 1.0)]
    for m in args.motores:
        pasos.append(("duty", args.duty if m == "a" else 0.0,
                      args.duty if m == "b" else 0.0, args.espera))
        pasos.append(("duty", 0.0, 0.0, 1.5))
    ensayo(args, "signo", None, pasos)


def cmd_curva(args):
    sg = -1.0 if args.negativo else 1.0
    pasos = [("duty", 0.0, 0.0, 1.0)]
    u = args.desde
    while u <= args.hasta + 1e-9:
        v = sg * u
        pasos.append(("duty", valores(args.motores, "a", v),
                      valores(args.motores, "b", v), args.espera))
        u += args.paso
    ensayo(args, "curva", None, pasos)


def cmd_escalon(args):
    def par(v):
        return ("duty", valores(args.motores, "a", v),
                valores(args.motores, "b", v), args.espera)
    pasos = [par(args.base), par(args.base)]   # asentarse en la base
    for _ in range(args.repeticiones):
        pasos += [par(args.alto), par(args.base)]
    ensayo(args, "escalon", None, pasos)


def cmd_lazo(args):
    ajuste = {}
    for k, v in (("kp", args.kp), ("ki", args.ki), ("i_max", args.i_max),
                 ("tau_ref_ms", args.tau_ref)):
        if v is not None:
            ajuste[k] = v
    rpms = [float(x) for x in args.rpm.split(",")]

    def preparar(barco):
        barco.ajustar(**ajuste, lazo=True)
        barco.esperar_ajuste(dict(ajuste, lazo=True))
        # En modo rpm con setpoint 0 el lazo ya puede cerrarse: esperar a
        # que este cerrado antes de mover nada.
        barco.comandar("rpm", 0.0, 0.0)
        fin = time.monotonic() + 3.0
        while time.monotonic() < fin:
            st = barco.ultimo_estado()
            if all(st.get(m, {}).get("lazo") == "cerrado" for m in MOTORES):
                return
            time.sleep(0.1)
        st = barco.ultimo_estado()
        barco.parar()
        sys.exit("el lazo no se cerro: " + ", ".join(
            f"{m.upper()}: lazo={st.get(m, {}).get('lazo')} "
            f"enc={st.get(m, {}).get('enc')} "
            f"trabado={st.get(m, {}).get('trabado')}" for m in MOTORES))

    pasos = [("rpm", 0.0, 0.0, 0.5)]
    for r in rpms:
        pasos.append(("rpm", valores(args.motores, "a", r),
                      valores(args.motores, "b", r), args.espera))
    pasos.append(("rpm", 0.0, 0.0, 1.5))
    ensayo(args, "lazo", preparar, pasos)


def cmd_analizar(args):
    d, meta, base = cargar(args.csv)
    if args.lambda_ is not None:
        meta.setdefault("args", {})["lambda"] = args.lambda_
    tipo = args.tipo or meta["tipo"]
    if tipo not in ANALISIS:
        sys.exit(f"no se que ensayo es '{tipo}': pasar --tipo")
    print(f"{os.path.relpath(args.csv)}: {len(d['t_ms'])} muestras, "
          f"{meta.get('perdidas', '?')} perdidas")
    ANALISIS[tipo](d, meta, base, args.mostrar)


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--broker", default="localhost")
    ap.add_argument("--prefix", default="barco")
    ap.add_argument("--datos", default=DATOS,
                    help="carpeta donde guardar los ensayos (datos/)")
    ap.add_argument("--mostrar", action="store_true",
                    help="abrir los graficos ademas de guardarlos")
    sub = ap.add_subparsers(dest="cmd", required=True)

    def comunes(p, espera):
        p.add_argument("--motores", default="ab", choices=["ab", "a", "b"])
        p.add_argument("--espera", type=float, default=espera,
                       help="segundos en cada setpoint")

    p = sub.add_parser("signo", help="sentido de giro y encoders")
    comunes(p, 2.5)
    p.add_argument("--duty", type=float, default=85.0,
                   help="duty de prueba (por encima del arranque)")
    p.set_defaults(func=cmd_signo)

    p = sub.add_parser("curva", help="barrido duty -> rpm")
    comunes(p, 2.5)
    p.add_argument("--desde", type=float, default=40.0)
    p.add_argument("--hasta", type=float, default=100.0)
    p.add_argument("--paso", type=float, default=5.0)
    p.add_argument("--negativo", action="store_true",
                   help="barrer marcha atras")
    p.set_defaults(func=cmd_curva)

    p = sub.add_parser("escalon", help="escalones de duty: K y tau")
    comunes(p, 2.0)
    p.add_argument("--base", type=float, default=80.0)
    p.add_argument("--alto", type=float, default=95.0)
    p.add_argument("--repeticiones", type=int, default=3)
    p.add_argument("--lambda", dest="lambda", type=float, default=1.0,
                   help="lazo cerrado = lambda * tau (menor = mas rapido)")
    p.set_defaults(func=cmd_escalon)

    p = sub.add_parser("lazo", help="escalones de rpm con el lazo cerrado")
    comunes(p, 3.0)
    p.add_argument("--rpm", default="80,110,80",
                   help="setpoints separados por coma")
    p.add_argument("--kp", type=float)
    p.add_argument("--ki", type=float)
    p.add_argument("--i-max", type=float)
    p.add_argument("--tau-ref", type=float, help="ms")
    p.set_defaults(func=cmd_lazo)

    p = sub.add_parser("analizar", help="volver a analizar un CSV")
    p.add_argument("csv")
    p.add_argument("--tipo", choices=sorted(ANALISIS))
    p.add_argument("--lambda", dest="lambda_", type=float,
                   help="(escalon) lambda / tau para las ganancias")
    p.set_defaults(func=cmd_analizar)

    args = ap.parse_args()
    if not args.mostrar:
        matplotlib.use("Agg")
    args.func(args)
    if args.mostrar:
        import matplotlib.pyplot as plt
        plt.show()


if __name__ == "__main__":
    main()
