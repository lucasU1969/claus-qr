#!/usr/bin/env bash
# Mantiene un setpoint en los dos motores reenviandolo a 5 Hz (el firmware se
# detiene si pasa 1 s sin comandos). Ctrl-C envia stop. Antes pide el modo RC:
# los comandos de motor solo se aplican en RC (FSM.md).
#
#   scripts/motores.sh rpm  90 -70      # RPM motor A y motor B
#   scripts/motores.sh duty 80 0        # duty % (calibracion)
#
# Variables opcionales: BROKER (localhost), PREFIX (barco).
set -euo pipefail

if [[ $# -ne 3 || ( $1 != rpm && $1 != duty ) ]]; then
    echo "uso: $0 rpm|duty <motor_a> <motor_b>" >&2
    exit 1
fi
num='^-?[0-9]+([.][0-9]+)?$'
if [[ ! $2 =~ $num || ! $3 =~ $num ]]; then
    echo "los setpoints tienen que ser numeros" >&2
    exit 1
fi

BROKER=${BROKER:-localhost}
TOPIC=${PREFIX:-barco}/motor/cmd
MSG="{\"${1}_a\":${2},\"${1}_b\":${3}}"

stop() { mosquitto_pub -h "$BROKER" -t "$TOPIC" -m '{"stop":true}' || true; }
trap stop EXIT
trap 'exit 130' INT TERM

mosquitto_pub -h "$BROKER" -t "${PREFIX:-barco}/fsm/cmd" -m '{"orden":"rc"}'
echo "enviando $MSG a $TOPIC (Ctrl-C para detener)"
while true; do echo "$MSG"; sleep 0.2; done | mosquitto_pub -h "$BROKER" -t "$TOPIC" -l
