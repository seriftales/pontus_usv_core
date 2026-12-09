#!/usr/bin/env bash
set -e

# paths
WS_DIR="$HOME/vrx_ws"
PONTUS_DIR="$WS_DIR/src/pontus"
LOG_DIR="$PONTUS_DIR/logs"
PARM_FILE="$PONTUS_DIR/pontus_simulation/config/pontus_sitl.parm"
PERCEPTION_PARAMS="$PONTUS_DIR/pontus_perception/config/perception_params.yaml"
CONTROL_PARAMS="$PONTUS_DIR/pontus_control/config/control_params.yaml"
ARDUPILOT_DIR="$HOME/ardupilot"

mkdir -p "$LOG_DIR"
STAMP=$(date +"%Y%m%d_%H%M%S")

# ROS 2 Jazzy ve workspace ortami
source /opt/ros/jazzy/setup.bash
source "$WS_DIR/install/setup.bash"

PIDS=()

cleanup() {
  echo ""
  echo "[PONTUS] Sistem kapatiliyor, tum arka plan surecleri temizleniyor..."
  for pid in "${PIDS[@]}"; do
    if kill -0 "$pid" 2>/dev/null; then
      kill -TERM "$pid" 2>/dev/null || true
    fi
  done
  # Gazebo, ArduRover ve MAVProxy alt sureclerini temizle
  pkill -f "mavproxy" 2>/dev/null || true
  pkill -f "ardurover" 2>/dev/null || true
  pkill -f "gz sim" 2>/dev/null || true
  echo "[PONTUS] Temizlik tamamlandi."
}
trap cleanup EXIT INT TERM

echo "=========================================="
echo "  PONTUS Simulation "
echo "  Log dizini: $LOG_DIR"
echo "=========================================="

# 1. Gazebo Simulasyonu
echo "[1/5] Gazebo baslatiliyor..."
ros2 launch pontus_simulation simulation.launch.py > "$LOG_DIR/gazebo_$STAMP.log" 2>&1 &
PIDS+=($!)

echo "      /clock topic'i bekleniyor..."
until ros2 topic list 2>/dev/null | grep -q "^/clock$"; do
  sleep 1
done
echo "      Gazebo hazir."

# 2. ArduPilot SITL
echo "[2/5] ArduPilot SITL baslatiliyor..."
"$ARDUPILOT_DIR/Tools/autotest/sim_vehicle.py" \
  -v Rover \
  -f rover-skid \
  --model JSON \
  -w \
  --no-rebuild \
  --custom-location=-33.724223,150.679736,0,0 \
  --add-param-file="$PARM_FILE" \
  --out=udp:127.0.0.1:14550 \
  --out=udp:127.0.0.1:14551 \
  --mavproxy-args="--daemon" > "$LOG_DIR/sitl_$STAMP.log" 2>&1 &
PIDS+=($!)

sleep 5

# 3. MAVROS
echo "[3/5] MAVROS baslatiliyor (udp://:14551@)..."
ros2 launch mavros apm.launch fcu_url:=udp://:14551@ > "$LOG_DIR/mavros_$STAMP.log" 2>&1 &
PIDS+=($!)

echo "      MAVROS FCU baglantisi bekleniyor..."
until ros2 topic echo /mavros/state --once 2>/dev/null | grep -q "connected: true"; do
  sleep 2
done
echo "      MAVROS -> SITL baglantisi kuruldu."

# 4. Algilama Dugumu (pontus_perception)
echo "[4/5] pontus_perception baslatiliyor..."
ros2 run pontus_perception perception_node --ros-args \
  --params-file "$PERCEPTION_PARAMS" > "$LOG_DIR/perception_$STAMP.log" 2>&1 &
PIDS+=($!)

echo "      /pontus/perception/set_mode servisi bekleniyor..."
until ros2 service list 2>/dev/null | grep -q "^/pontus/perception/set_mode$"; do
  sleep 1
done
echo "      Algilama dugumu hazir."

# 5. Kontrol Dugumu (pontus_control)
echo "[5/5] pontus_control baslatiliyor..."
echo "      Gorevi baslatmak icin baska terminalde:"
echo "      ros2 service call /pontus/control/set_mode pontus_interfaces/srv/SetMode \"{mode: 1}\""
echo "------------------------------------------"

ros2 run pontus_control control_node --ros-args \
  --params-file "$CONTROL_PARAMS" \
  -p log_dir:="$LOG_DIR"