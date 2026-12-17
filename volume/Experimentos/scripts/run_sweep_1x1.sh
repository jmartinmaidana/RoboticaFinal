#!/usr/bin/env bash
# Ejecuta el barrido 1x1 de E2. Debe correrse dentro del contenedor ROS 2.
# Por defecto reinicia CoppeliaSim automáticamente entre corridas.

set -eo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="${WS_ROOT:-/root/ros2_ws/src/robotica}"
OUT_ROOT="${OUT_ROOT:-$WS_ROOT/Experimentos/sweep_1x1}"
DURATION="${DURATION:-215}"
PAUSE="${PAUSE:-1}"
AUTO_RESET="${AUTO_RESET:-1}"
ONLY="${ONLY:-}"
SCENE="${SCENE:-$WS_ROOT/ArchivosCoppeliaRviz/omni_ekf.ttt}"

source /opt/ros/humble/setup.bash
source /root/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID="${SWEEP_ROS_DOMAIN_ID:-12}"
export ROS_LOCALHOST_ONLY="${SWEEP_ROS_LOCALHOST_ONLY:-1}"

RUNS=(
  "0.4 0.4 3.0 0.1"
  "0.2 0.2 3.0 0.1"
  "0.6 0.6 3.0 0.1"
  "0.8 0.8 3.0 0.1"
  "0.4 0.4 1.0 0.1"
  "0.4 0.4 2.0 0.1"
  "0.4 0.4 5.0 0.1"
  "0.4 0.4 3.0 0.05"
  "0.4 0.4 3.0 0.20"
  "0.6 0.4 3.0 0.1"
  "0.4 0.6 3.0 0.1"
)

wait_for_clock() {
  local i
  for i in $(seq 1 60); do
    if ros2 topic list 2>/dev/null | grep -qx "/clock"; then
      return 0
    fi
    sleep 1
  done
  echo "ERROR: no hay /clock. Cargá omni_ekf.ttt en CoppeliaSim y presioná Play." >&2
  return 1
}

reset_sim() {
  if [[ "$AUTO_RESET" == "1" ]]; then
    echo "Reiniciando la escena de CoppeliaSim..."
    python3 "$SCRIPT_DIR/reset_coppelia.py" --scene "$SCENE" || {
      echo "ERROR: no se pudo reiniciar CoppeliaSim." >&2
      return 1
    }
  elif [[ "$PAUSE" == "1" ]]; then
    read -r -p "Resetear CoppeliaSim, dar Play y presionar Enter para continuar..." _ || true
  else
    echo "Resetear CoppeliaSim y dar Play. Esperando 10 s..."
    sleep 10
  fi
}

run_one() {
  local kx="$1" ky="$2" kth="$3" lookahead="$4"
  local is_last="${5:-0}"
  local name="KX${kx}_KY${ky}_KTH${kth}_L${lookahead}"
  local run_dir="$OUT_ROOT/$name"
  local launch_log="$run_dir/launch.log"
  local logger_log="$run_dir/state_logger.log"
  local state_csv="$run_dir/state.csv"
  local pose_csv="$run_dir/poses_vs_goal.csv"

  if [[ -n "$ONLY" && "$name" != *"$ONLY"* ]]; then
    return 0
  fi

  mkdir -p "$run_dir"
  reset_sim
  wait_for_clock
  sleep 2

  echo
  echo "=== $name ==="
  echo "Duración: ${DURATION} s"
  echo "Salida:   $run_dir"

  (
    cd "$run_dir"

    set +e
    timeout --signal=INT --kill-after=15s "$DURATION" \
      ros2 launch lazo_cerrado lazo_cerrado_1x1.launch.py \
      KX:="$kx" KY:="$ky" KTH:="$kth" lookahead:="$lookahead" \
      path:="$pose_csv" >"$launch_log" 2>&1 &
    local launch_pid=$!

    sleep 2

    python3 "$SCRIPT_DIR/state_logger.py" \
      --out "$state_csv" >"$logger_log" 2>&1 &
    local logger_pid=$!

    wait "$launch_pid"
    local launch_status=$?
    set -e

    kill -INT "$logger_pid" 2>/dev/null || true
    wait "$logger_pid" 2>/dev/null || true

    if [[ ! -s "$state_csv" || "$(wc -l < "$state_csv")" -le 1 ]]; then
      echo "ADVERTENCIA: $state_csv quedó vacío. Revisá $launch_log y $logger_log." >&2
    fi

    if [[ "$launch_status" -ne 0 && "$launch_status" -ne 124 && "$launch_status" -ne 130 ]]; then
      echo "ADVERTENCIA: ros2 launch terminó con estado $launch_status." >&2
    fi
  )

  if [[ "$is_last" == "1" ]]; then
    echo "Última corrida del barrido."
  fi
}

mkdir -p "$OUT_ROOT"
echo "Barrido E2 1x1 en $OUT_ROOT"

for i in "${!RUNS[@]}"; do
  is_last=0
  if (( i == ${#RUNS[@]} - 1 )); then
    is_last=1
  fi
  # shellcheck disable=SC2086
  run_one ${RUNS[$i]} "$is_last"
done

echo
echo "Barrido terminado. Procesar con:"
echo "  python3 $WS_ROOT/Informe/scripts/plot_metrics.py"
