#!/usr/bin/env bash
# Descarga Bluepad32 (joystick por Bluetooth) y arma esp32/components/, que
# ESP-IDF compila como componentes del proyecto. Correr una vez, antes del
# primer `pio run`. esp32/components/ esta en .gitignore: cada uno lo genera.
#
#   scripts/instalar_bluepad32.sh
#
# Bluepad32 4.2.0 es la ultima version que soporta ESP-IDF 5.3 (el del
# proyecto). Trae BTstack como submodulo. Las copias de BTstack son las mismas
# que hace port/esp32/integrate_btstack.py, escritas aca a mano.
set -euo pipefail

VERSION=4.2.0
URL=https://github.com/ricardoquesada/bluepad32.git

ROOT=$(cd "$(dirname "$0")/.." && pwd)
DEST=$ROOT/esp32/components
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT

echo "descargando Bluepad32 $VERSION..."
git clone --quiet --depth 1 --branch "$VERSION" \
    --recurse-submodules --shallow-submodules "$URL" "$TMP/bp32"

SRC=$TMP/bp32/src/components
BT=$TMP/bp32/external/btstack

rm -rf "$DEST"
mkdir -p "$DEST"

# Bluepad32 y los dos componentes de consola de los que depende.
for c in bluepad32 cmd_nvs cmd_system; do
    cp -r "$SRC/$c" "$DEST/$c"
done

# BTstack como componente de ESP-IDF.
cp -r "$BT/port/esp32/components/btstack" "$DEST/btstack"
for d in src 3rd-party/bluedroid 3rd-party/hxcmod-player \
         3rd-party/lwip/dhcp-server 3rd-party/lc3-google 3rd-party/md5 \
         3rd-party/micro-ecc 3rd-party/yxml platform/freertos platform/lwip \
         tool; do
    mkdir -p "$DEST/btstack/$(dirname "$d")"
    cp -r "$BT/$d" "$DEST/btstack/$d"
done
mkdir -p "$DEST/btstack/platform/embedded"
for f in hal_time_ms.h hal_uart_dma.h hci_dump_embedded_stdout.h \
         hci_dump_embedded_stdout.c; do
    cp "$BT/platform/embedded/$f" "$DEST/btstack/platform/embedded/"
done

echo "$VERSION" > "$DEST/BLUEPAD32_VERSION"
echo "listo: $DEST"
echo "si ya habias compilado antes, borrar esp32/sdkconfig.esp32devkitc"
