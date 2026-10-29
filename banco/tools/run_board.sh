#!/bin/sh
# Corre el banco completo en una plataforma, para cada PG_N, y guarda los
# resultados en docs/informe/datos/<plataforma>/N<n>/ (para docs/informe/make_report.py).
#
#   tools/run_board.sh pc
#   tools/run_board.sh stm32f411 [puerto]   Black Pill por DFU (sin puerto: lee el log de la flash)
#   tools/run_board.sh esp32 [puerto]       por defecto /dev/ttyUSB0
#   tools/run_board.sh rp2350 [puerto]      por defecto /dev/ttyACM0 (RP2_MNT: dónde se monta en BOOTSEL)
#
# Variables: NS="6 11 16 21 26 31"  RUNS=10  PY=python3 (con pyserial para las placas)
set -eu

PLAT=${1:?uso: $0 pc|stm32f411|esp32|rp2350 [puerto]}
PORT=${2:-}
NS=${NS:-"6 11 16 21 26 31"}
RUNS=${RUNS:-10}
PY=${PY:-python3}
BANCO=$(cd "$(dirname "$0")/.." && pwd)
DATA=$BANCO/../docs/informe/datos/$PLAT
CAPTURE="$PY $BANCO/tools/capture.py"
TIMEOUT=900 # [s] sin datos: un plan largo en una placa lenta tarda menos que esto

ask() { printf '\n>>> %s y pulsar Enter ' "$1"; read -r _; }

wait_port() { # espera a que aparezca el puerto (la RP2350 tarda en enumerar)
    i=0
    while [ ! -e "$1" ] && [ $i -lt 30 ]; do sleep 0.5; i=$((i + 1)); done
    [ -e "$1" ] || { echo "no aparece $1" >&2; return 1; }
}

run_pc() { # N OUT
    make -s -C "$BANCO" host PG_N="$1" RUNS="$RUNS" >/dev/null
    "$BANCO/build/host/banco" | $CAPTURE - --out "$2" --quiet
}

run_stm32f411() {
    make -s -C "$BANCO" PG_N="$1" RUNS="$RUNS" > "$2/size.txt"
    ask "STM32 N=$1: poner la Black Pill en DFU (mantener BOOT0, pulsar y soltar NRST, soltar BOOT0)"
    if [ -n "$PORT" ]; then
        # Con adaptador USB-serie en PA9: se escucha antes de grabar, así no se
        # pierde el comienzo (dfu-util arranca el firmware al terminar).
        $CAPTURE "$PORT" --out "$2" --timeout $TIMEOUT --quiet &
        cap=$!
        sleep 1
        make -s -C "$BANCO" flash-dfu PG_N="$1" RUNS="$RUNS" >/dev/null
        wait $cap
    else
        make -s -C "$BANCO" flash-dfu PG_N="$1" RUNS="$RUNS" >/dev/null
        echo "corriendo... (varios minutos; el LED queda encendido mientras calcula)"
        ask "Cuando el LED parpadee (lento = OK, rápido = falla), volver a poner la placa en DFU"
        make -s -C "$BANCO" read-log LOG_OUT="$2" >/dev/null
    fi
}

idf_env() {
    # El activate_*.sh de EIM sale con "exit 1" si no detecta que lo cargaron con
    # "source" (desde un script no lo detecta): se usa su modo -e, que imprime
    # las variables, y se cargan acá. Su PATH no incluye el del sistema.
    act=$HOME/.espressif/tools/activate_idf_v6.1.sh
    while IFS='=' read -r key value; do
        case $key in
            PATH) PATH=$value:$PATH ;;
            SYSTEM_PATH | '') ;;
            *) export "$key=$value" ;;
        esac
    done <<EOF
$(sh "$act" -e)
EOF
    export PATH
}

run_esp32() {
    PORT=${PORT:-/dev/ttyUSB0}
    dir=$BANCO/ports/esp32
    idf_env
    (cd "$dir" && idf.py -B "build/N$1" -DPG_N="$1" -DRUNS="$RUNS" \
        -DSDKCONFIG="build/N$1/sdkconfig" -p "$PORT" build flash >/dev/null)
    (cd "$dir" && idf.py -B "build/N$1" -DSDKCONFIG="build/N$1/sdkconfig" size) > "$2/size.txt" 2>&1 || true
    $CAPTURE "$PORT" --reset --out "$2" --timeout $TIMEOUT --quiet
}

# Unidad que monta la RP2350 en modo BOOTSEL (por defecto, la del escritorio).
RP2_MNT=${RP2_MNT:-/run/media/$USER/RP2350}

run_rp2350() {
    PORT=${PORT:-/dev/ttyACM0}
    dir=$BANCO/ports/rp2350
    cmake -S "$dir" -B "$dir/build/N$1" -G Ninja -DPG_N="$1" -DRUNS="$RUNS" \
        -DPICOTOOL_FETCH_FROM_GIT_PATH="$dir/build/picotool-src" >/dev/null
    ninja -C "$dir/build/N$1" >/dev/null
    arm-none-eabi-size "$dir/build/N$1/banco.elf" > "$2/size.txt"
    # A BOOTSEL: el firmware del pico-sdk se reinicia ahí si se abre el puerto a
    # 1200 baudios (el picotool que baja el SDK puede venir sin soporte USB).
    if ! findmnt -rn "$RP2_MNT" >/dev/null && [ -e "$PORT" ]; then
        $PY -c "import serial, time; s = serial.Serial('$PORT', 1200); time.sleep(0.2); s.close()" \
            2>/dev/null || true
    fi
    i=0
    while ! findmnt -rn "$RP2_MNT" >/dev/null && [ $i -lt 120 ]; do sleep 0.5; i=$((i + 1)); done
    if ! findmnt -rn "$RP2_MNT" >/dev/null; then
        ask "RP2350 N=$1: poner la placa en BOOTSEL y montar la unidad RP2350 en $RP2_MNT"
    fi
    cp "$dir/build/N$1/banco.uf2" "$RP2_MNT/" && sync
    sleep 2
    wait_port "$PORT"
    $CAPTURE "$PORT" --start --out "$2" --timeout $TIMEOUT --quiet
}

case $PLAT in
    pc | stm32f411 | esp32 | rp2350) ;;
    *) echo "plataforma desconocida: $PLAT" >&2; exit 2 ;;
esac

for N in $NS; do
    OUT=$DATA/N$N
    rm -rf "$OUT"
    mkdir -p "$OUT"
    echo "== $PLAT PG_N=$N (RUNS=$RUNS)"
    start=$(date +%s)
    if "run_$PLAT" "$N" "$OUT"; then :; else echo "   (terminó con error: ver $OUT/log.txt)"; fi
    grep -E "^(COLD|SETUP)," "$OUT/log.txt" 2>/dev/null | sed 's/^/   /' || true
    grep -E "^RESULTADO" "$OUT/log.txt" 2>/dev/null | sed 's/^/   /' || true
    echo "   $(($(date +%s) - start)) s"
done
echo "listo: $DATA"
