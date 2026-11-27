#!/usr/bin/env python3
"""Junta mediciones de barco/sonar/state y resume cada sensor.

    scripts/sonar_stats.py                       # 10 s
    scripts/sonar_stats.py --real-mm 500         # compara con la distancia real
    scripts/sonar_stats.py --segundos 30 --sensor 1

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


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--broker", default="localhost")
    ap.add_argument("--prefix", default="barco")
    ap.add_argument("--segundos", type=int, default=10)
    ap.add_argument("--sensor", type=int, choices=(1, 2, 3))
    ap.add_argument("--real-mm", type=float, help="distancia real al objeto")
    args = ap.parse_args()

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
