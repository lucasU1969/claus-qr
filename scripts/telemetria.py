#!/usr/bin/env python3
"""Graba barco/telemetria y mide si llega estable.

    scripts/telemetria.py                          # 30 s, solo el resumen
    scripts/telemetria.py --segundos 60 --csv datos/telemetria.csv
    scripts/telemetria.py --broker 172.23.32.11

Resume: frecuencia real, jitter (del lado del ESP32 y de llegada a la laptop),
mensajes perdidos (huecos en seq) y datos viejos de cada sensor. Solo usa la
libreria estandar y mosquitto_sub.
"""
import argparse
import csv
import json
import os
import statistics
import subprocess
import sys
import time

# Edad a partir de la cual un dato se considera viejo (ms). Los sonares miden
# por turnos de 60 ms, la bateria cada 100 ms y la IMU cada 10 ms.
STALE_MS = {"sonar": 500, "bat": 3000, "imu": 200}

CSV_FIELDS = [
    "t_laptop_s", "seq", "ts_ms",
    "motor_a_mode", "motor_a_target", "motor_a_rpm_ref", "motor_a_rm",
    "motor_a_duty", "motor_a_rpm", "motor_a_lazo",
    "motor_a_enc", "motor_a_trabado", "motor_a_timeout",
    "motor_b_mode", "motor_b_target", "motor_b_rpm_ref", "motor_b_rm",
    "motor_b_duty", "motor_b_rpm", "motor_b_lazo",
    "motor_b_enc", "motor_b_trabado", "motor_b_timeout",
    "sonar1_estado", "sonar1_mm", "sonar1_edad_ms",
    "sonar2_estado", "sonar2_mm", "sonar2_edad_ms",
    "sonar3_estado", "sonar3_mm", "sonar3_edad_ms",
    "bat_v", "bat_pct", "bat_nivel", "bat_edad_ms",
    "imu_rumbo", "imu_giro_dps", "imu_roll", "imu_pitch", "imu_estado",
    "imu_edad_ms",
]


def collect(broker, topic, seconds):
    """Lista de (t_llegada_s, mensaje). t_llegada es relativo al primero."""
    cmd = ["mosquitto_sub", "-h", broker, "-t", topic, "-R",
           "-W", str(seconds)]
    msgs = []
    try:
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, text=True, bufsize=1)
    except FileNotFoundError:
        sys.exit("falta mosquitto_sub: sudo apt install mosquitto-clients")
    t0 = None
    try:
        for line in proc.stdout:
            now = time.monotonic()
            try:
                msg = json.loads(line)
            except ValueError:
                continue
            if t0 is None:
                t0 = now
            msgs.append((now - t0, msg))
    except KeyboardInterrupt:
        proc.terminate()
    proc.wait()
    if proc.returncode not in (0, 27, -15):   # 27 = se cumplio -W
        err = proc.stderr.read().strip()
        if err:
            sys.exit(f"mosquitto_sub fallo: {err}")
    return msgs


def flatten(t, m):
    row = {"t_laptop_s": f"{t:.3f}", "seq": m.get("seq"),
           "ts_ms": m.get("ts_ms")}
    for name, mot in m.get("motor", {}).items():
        row[f"motor_{name}_mode"] = mot.get("mode")
        row[f"motor_{name}_target"] = mot.get("target")
        row[f"motor_{name}_rpm_ref"] = mot.get("rpm_ref")
        row[f"motor_{name}_rm"] = mot.get("rm")
        row[f"motor_{name}_duty"] = mot.get("duty")
        row[f"motor_{name}_rpm"] = mot.get("rpm")
        row[f"motor_{name}_lazo"] = mot.get("lazo")
        row[f"motor_{name}_enc"] = mot.get("enc")
        row[f"motor_{name}_trabado"] = mot.get("trabado")
        row[f"motor_{name}_timeout"] = mot.get("timeout")
    for s in m.get("sonar", []):
        i = s.get("id")
        row[f"sonar{i}_estado"] = s.get("estado")
        row[f"sonar{i}_mm"] = s.get("mm")
        row[f"sonar{i}_edad_ms"] = s.get("edad_ms")
    bat = m.get("bat", {})
    row.update(bat_v=bat.get("v"), bat_pct=bat.get("pct"),
               bat_nivel=bat.get("nivel"), bat_edad_ms=bat.get("edad_ms"))
    imu = m.get("imu", {})
    row.update(imu_rumbo=imu.get("rumbo"), imu_giro_dps=imu.get("giro_dps"),
               imu_roll=imu.get("roll"), imu_pitch=imu.get("pitch"),
               imu_estado=imu.get("estado"), imu_edad_ms=imu.get("edad_ms"))
    return row


def save_csv(path, msgs):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=CSV_FIELDS, extrasaction="ignore")
        w.writeheader()
        for t, m in msgs:
            w.writerow(flatten(t, m))
    print(f"guardado: {path} ({len(msgs)} filas)")


def period_stats(label, values_ms):
    if len(values_ms) < 2:
        return
    mean = statistics.mean(values_ms)
    std = statistics.stdev(values_ms)
    print(f"  {label:<22} media {mean:6.1f} ms  desvio {std:5.1f}  "
          f"min {min(values_ms):6.1f}  max {max(values_ms):6.1f}")


def age_stats(label, ages, limit):
    """ages: edades en ms; None = el dato no existe."""
    missing = sum(a is None or a < 0 for a in ages)
    valid = [a for a in ages if a is not None and a >= 0]
    line = f"  {label:<8}"
    if valid:
        stale = sum(a > limit for a in valid)
        line += (f" edad media {statistics.mean(valid):6.0f} ms  "
                 f"max {max(valid):6.0f}  viejos (> {limit} ms): {stale}")
    if missing:
        line += f"  sin datos: {missing}"
    print(line)


def report(msgs, nominal_ms):
    seqs = [m["seq"] for _, m in msgs]
    ts = [m["ts_ms"] for _, m in msgs]
    arrivals = [t * 1000 for t, _ in msgs]

    # Huecos en seq: mensajes que el ESP32 genero y no llegaron (incluye los
    # que descarto por estar MQTT desconectado). Un seq que baja es un reinicio.
    lost = restarts = 0
    for a, b in zip(seqs, seqs[1:]):
        if b > a:
            lost += b - a - 1
        else:
            restarts += 1
    expected = len(msgs) + lost
    span_s = (ts[-1] - ts[0]) / 1000 if len(ts) > 1 else 0

    print(f"\n{len(msgs)} mensajes en {span_s:.1f} s (reloj del ESP32)")
    if span_s > 0:
        print(f"  frecuencia recibida: {(len(msgs) - 1) / span_s:.2f} Hz "
              f"(nominal {1000 / nominal_ms:.0f} Hz)")
    print(f"  perdidos: {lost} de {expected} ({100 * lost / expected:.1f} %)")
    if restarts:
        print(f"  el ESP32 se reinicio {restarts} vez/veces durante la medicion")

    print("periodo entre mensajes:")
    esp = [b - a for a, b, s1, s2 in zip(ts, ts[1:], seqs, seqs[1:])
           if s2 == s1 + 1]
    lap = [b - a for a, b, s1, s2 in zip(arrivals, arrivals[1:], seqs,
                                         seqs[1:]) if s2 == s1 + 1]
    period_stats("en el ESP32 (ts_ms)", esp)
    period_stats("llegada a la laptop", lap)

    print("edad de los datos:")
    sonar_ids = sorted({s["id"] for _, m in msgs for s in m.get("sonar", [])})
    for i in sonar_ids:
        ages = []
        for _, m in msgs:
            s = next((s for s in m.get("sonar", []) if s["id"] == i), None)
            ages.append(s["edad_ms"] if s else None)
        age_stats(f"sonar {i}", ages, STALE_MS["sonar"])
    age_stats("bateria", [m.get("bat", {}).get("edad_ms") for _, m in msgs],
              STALE_MS["bat"])
    age_stats("imu", [m.get("imu", {}).get("edad_ms") for _, m in msgs],
              STALE_MS["imu"])


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--broker", default="localhost")
    ap.add_argument("--prefix", default="barco")
    ap.add_argument("--segundos", type=int, default=30)
    ap.add_argument("--csv", help="archivo donde guardar los mensajes")
    ap.add_argument("--periodo-ms", type=float, default=100,
                    help="TELEM_PERIOD_MS del firmware (para comparar)")
    args = ap.parse_args()

    print(f"grabando {args.prefix}/telemetria durante {args.segundos} s "
          f"(Ctrl-C para cortar antes)...")
    msgs = collect(args.broker, f"{args.prefix}/telemetria", args.segundos)
    if not msgs:
        sys.exit("no llego ningun mensaje: ESP32 en la misma red y reflasheada?")
    if args.csv:
        save_csv(args.csv, msgs)
    report(msgs, args.periodo_ms)


if __name__ == "__main__":
    main()
