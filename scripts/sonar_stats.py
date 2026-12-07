#!/usr/bin/env python3
"""Junta mediciones de barco/sonar/state y resume cada sensor.

    scripts/sonar_stats.py                       # 10 s
    scripts/sonar_stats.py --real-mm 500         # compara con la distancia real
    scripts/sonar_stats.py --segundos 30 --sensor 1
    scripts/sonar_stats.py --ajuste 100 500 1000 2000   # calibra escala y offset

Con --ajuste pide poner el blanco en cada distancia, mide y ajusta por minimos
cuadrados real = SCALE * medido + OFFSET_MM para cada sensor. Usa la distancia
cruda (echo_us), asi que no importa la calibracion que tenga cargada el ESP32.

Solo usa la libreria estandar y mosquitto_sub.
"""
import argparse
import json
import statistics
import subprocess
import sys
from collections import Counter, defaultdict


def collect(broker, topic, seconds):
    cmd = ["mosquitto_sub", "-h", broker, "-t", topic, "-R", "-W", str(seconds)]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode not in (0, 27):  # 27 = se cumplio -W
        sys.exit(f"mosquitto_sub fallo: {proc.stderr.strip()}")
    readings = defaultdict(list)
    for line in proc.stdout.splitlines():
        try:
            msg = json.loads(line)
            readings[int(msg["id"])].append(msg)
        except (ValueError, KeyError, TypeError):
            continue
    return readings


def report(sensor, msgs, real_mm):
    total = len(msgs)
    counts = Counter(m["status"] for m in msgs)
    print(f"\nsonar {sensor}: {total} mediciones")
    for status, n in counts.most_common():
        print(f"  {status:<15} {n:4d}  ({100 * n / total:5.1f} %)")

    mm = [m["mm"] for m in msgs if m["status"] == "ok"]
    if not mm:
        return
    median = statistics.median(mm)
    std = statistics.stdev(mm) if len(mm) > 1 else 0.0
    print(f"  distancia (mm): mediana {median:.0f}  min {min(mm)}  "
          f"max {max(mm)}  desvio {std:.1f}")
    if real_mm:
        error = median - real_mm
        print(f"  error de la mediana: {error:+.0f} mm "
              f"({100 * error / real_mm:+.1f} %)")


# Igual que sonar_logic.c: 343 m/s, el pulso cubre ida y vuelta.
def raw_mm(echo_us):
    return echo_us * 343 / 2000


def fit_line(xs, ys):
    """Minimos cuadrados y = a * x + b."""
    mx, my = statistics.fmean(xs), statistics.fmean(ys)
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx == 0:
        return None
    a = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    return a, my - a * mx


def calibrate(args):
    distances = sorted(args.ajuste)
    if len(distances) < 2 or len(set(distances)) < 2:
        sys.exit("--ajuste necesita al menos dos distancias distintas")

    # medianas[sensor] = [(real, medido), ...]
    medians = defaultdict(list)
    for real in distances:
        input(f"\nblanco a {real:.0f} mm del sensor y Enter para medir...")
        print(f"midiendo {args.segundos} s...")
        readings = collect(args.broker, f"{args.prefix}/sonar/state",
                           args.segundos)
        if args.sensor:
            readings = {k: v for k, v in readings.items() if k == args.sensor}
        if not readings:
            sys.exit("no llego ninguna medicion: ESP32 conectada y reflasheada?")
        for sensor in sorted(readings):
            msgs = readings[sensor]
            ok = [raw_mm(m["echo_us"]) for m in msgs if m["status"] == "ok"]
            share = len(ok) / len(msgs)
            if not ok:
                print(f"  sonar {sensor}: ninguna medicion ok, se descarta")
                continue
            med = statistics.median(ok)
            std = statistics.stdev(ok) if len(ok) > 1 else 0.0
            print(f"  sonar {sensor}: medido {med:.0f} mm  desvio {std:.1f}  "
                  f"ok {100 * share:.0f} %")
            if share < 0.8:
                print("    pocas mediciones ok: revisar blanco y montaje")
            medians[sensor].append((real, med))

    print("\n---- ajuste: real = SCALE * medido + OFFSET_MM ----")
    for sensor in sorted(medians):
        pts = medians[sensor]
        line = fit_line([m for _, m in pts], [r for r, _ in pts])
        if len(pts) < 2 or line is None:
            print(f"\nsonar {sensor}: hacen falta dos distancias validas")
            continue
        scale, offset = line
        print(f"\nsonar {sensor} ({len(pts)} distancias)")
        print("  real    medido  corregido  residuo")
        for real, med in pts:
            corr = scale * med + round(offset)
            print(f"  {real:5.0f}  {med:7.0f}  {corr:9.0f}  {corr - real:+7.1f}")
        if len(pts) == 2:
            print("  con dos distancias la recta pasa justo: medir 3 o mas "
                  "para ver el residuo real")
        if not 0.9 <= scale <= 1.1:
            print("  escala lejos de 1: probablemente el sensor tomo otro eco "
                  "en alguna distancia")
        print(f"  #define SONAR_{sensor}_SCALE          {scale:.4f}f")
        print(f"  #define SONAR_{sensor}_OFFSET_MM      {round(offset)}")
    print("\ncopiar los #define a esp32/include/config.h y reflashear")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--broker", default="localhost")
    ap.add_argument("--prefix", default="barco")
    ap.add_argument("--segundos", type=int, default=10)
    ap.add_argument("--sensor", type=int, choices=(1, 2, 3))
    ap.add_argument("--real-mm", type=float, help="distancia real al objeto")
    ap.add_argument("--ajuste", type=float, nargs="+", metavar="MM",
                    help="distancias reales para ajustar escala y offset")
    args = ap.parse_args()

    if args.ajuste:
        calibrate(args)
        return

    print(f"midiendo {args.segundos} s...")
    readings = collect(args.broker, f"{args.prefix}/sonar/state", args.segundos)
    if args.sensor:
        readings = {k: v for k, v in readings.items() if k == args.sensor}
    if not readings:
        sys.exit("no llego ninguna medicion: ESP32 conectada y reflasheada?")
    for sensor in sorted(readings):
        report(sensor, readings[sensor], args.real_mm)


if __name__ == "__main__":
    main()
