#!/usr/bin/env bash
# run_timing_test.sh
#
# Test 2: timing de predict(). Robot estacionario.
# Uso:
#   ./run_timing_test.sh run_01
#
# Requiere haber aplicado el parche de patches/ekf_timing_instrumentation.md
# y recompilado el paquete.

set -euo pipefail

RUN_NAME="${1:?Uso: ./run_timing_test.sh <nombre_run>}"
mkdir -p timing_results
OUT_CSV="$(pwd)/timing_results/${RUN_NAME}.csv"

echo "=================================================="
echo " Test de timing: ${RUN_NAME}"
echo " Robot debe estar QUIETO y ya calibrado."
echo " Salida: ${OUT_CSV}"
echo "=================================================="
read -rp "Pulsa Enter para lanzar el nodo... "

ros2 run pi_serial_bridge pi_sensors_publisher \
  --ros-args -p timing_output_path:="${OUT_CSV}" &
NODE_PID=$!

echo "Nodo lanzado (PID ${NODE_PID}). Esperando a que se completen las 10000 muestras..."
echo "(esto tarda ~10 s desde que termina la calibración; el nodo lo indica por log)"

# Espera activa a que aparezca el CSV, con timeout de seguridad
TIMEOUT_S=60
elapsed=0
until [ -f "${OUT_CSV}" ] || [ "${elapsed}" -ge "${TIMEOUT_S}" ]; do
  sleep 1
  elapsed=$((elapsed + 1))
done

if [ ! -f "${OUT_CSV}" ]; then
  echo "ERROR: no se generó ${OUT_CSV} en ${TIMEOUT_S}s. ¿Se calibró el robot?"
  kill "${NODE_PID}" 2>/dev/null || true
  exit 1
fi

echo "CSV generado. Puedes detener el nodo (Ctrl+C) o dejarlo corriendo normalmente."
echo "Calculando estadísticas..."
python3 "$(dirname "$0")/timing_stats.py" "${OUT_CSV}"
