#!/bin/bash
# =====================================================================
# ENGEL (AGAC) TESTI: tek drone, gercek Gazebo baylands, sahte UGV. drone_mission'in mesafe sensorleriyle
# agactan kacmasini dener (senaryo: engel_testi.py).
#   Agac (92, 57): tepesi ~20 m (zeminden ~18-20 m). Drone agacin 42 m batisinda (50, 57) dogar.
#   1. GECIS  : sahte UGV agacin dogusunda (125, 57) -> drone 15 m'de dogrudan agacin icinden gecmek ister
#   2. ALCALMA: sahte UGV agacin altina (92, 57) -> 15 m'lik hedef agacin icinde
#
#   ./engel_testi.sh            # Gazebo GUI'siz (bellek ~2 GB)
#   GUI=1 ./engel_testi.sh      # Gazebo penceresiyle izlemek icin
#   ASAMA=gecis ./engel_testi.sh    # yalnizca 1 (onde agac: kacis) | ASAMA=alcalma: yalnizca 2 (altta agac)
# Kayit: suru_kayit/engel_testi_<tarih>/ (iz.csv, agac_mesafesi.csv, drone_mission.log, px4.log ...)
# gorev.sh / suru_test.sh ile ayni anda calismaz (ayni PX4 / Gazebo).
# =====================================================================
WS="$HOME/ros2_swarm_drones_ws"
PX4_DIR="$HOME/PX4-Autopilot"
WORLD=baylands
MODEL_STORE="$HOME/.simulation-gazebo"
KAYIT="$WS/suru_kayit/engel_testi_$(date +%Y-%m-%d_%H-%M-%S)"
DOGUS="50.0,57.0,0.3"                   # drone (x, y, z); zemin ~ -0.9
AGAC_NOKTALARI="${AGAC_NOKTALARI:-$WS/suru_kayit/agac_noktalari.npy}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"   # gorev ROS trafigine karismasin

if pgrep -x px4 >/dev/null || pgrep -f "^gz sim" >/dev/null; then
    echo "[x] Calisan PX4 / Gazebo var; once onlari kapatin."
    exit 1
fi
mkdir -p "$KAYIT"
source /opt/ros/jazzy/setup.bash
source "$HOME/px4_ros2_ws/install/setup.bash"
source "$WS/install/setup.bash"

# Gazebo sensorleri (kamera, mesafe) NVIDIA'da render etsin (gorev.sh ile ayni); GUI'siz modda
# --headless-rendering (EGL) gerekli, yoksa sensorler hic veri uretmiyor
if nvidia-smi -L >/dev/null 2>&1; then
    export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
    export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
fi

PIDS=""
kapat() {
    trap '' INT TERM
    echo "[*] kapatiliyor..."
    for p in $PIDS; do kill -TERM "$p" 2>/dev/null; done
    sleep 2
    pkill -f "lib/move_drone/drone_mission.*engel_testi" 2>/dev/null
    pkill -f "parameter_bridge.*mesafe_link/sensor" 2>/dev/null     # ros2 run'in alt sureci kapanmayabiliyor
    pkill -f "MicroXRCEAgent udp4 -p 8888" 2>/dev/null
    pkill -x px4 2>/dev/null
    pkill -f "^gz sim" 2>/dev/null
    sleep 1
    for p in $PIDS; do kill -9 "$p" 2>/dev/null; done
    pkill -9 -x px4 2>/dev/null
    pkill -9 -f "^gz sim" 2>/dev/null
}
trap kapat EXIT INT TERM

GUI_AD="GUI yok"
[ "${GUI:-0}" = 1 ] && GUI_AD="GUI acik"
echo "[1/5] Gazebo ($WORLD, $GUI_AD)..."
GZ_ARG="-s --headless-rendering"
[ "${GUI:-0}" = 1 ] && GZ_ARG=""
( GZ_SIM_RESOURCE_PATH="$MODEL_STORE/models:$GZ_SIM_RESOURCE_PATH" \
  GZ_SIM_SYSTEM_PLUGIN_PATH="$GZ_SIM_SYSTEM_PLUGIN_PATH:$MODEL_STORE/plugins:/opt/ros/jazzy/lib" \
  GZ_SIM_SERVER_CONFIG_PATH="$MODEL_STORE/server.config" \
  exec gz sim -r $GZ_ARG "$MODEL_STORE/worlds/$WORLD.sdf" ) > "$KAYIT/gazebo.log" 2>&1 &
PIDS="$PIDS $!"
for _ in $(seq 120); do
    gz service -l 2>/dev/null | grep -q "^/world/$WORLD/create$" && break
    sleep 1
done
gz service -l 2>/dev/null | grep -q "^/world/$WORLD/create$" || { echo "[x] Gazebo acilmadi ($KAYIT/gazebo.log)"; exit 1; }

echo "[2/5] MicroXRCEAgent + PX4 (x500_gimbal, $DOGUS; yer istasyonu kontrolu kapali)..."
MicroXRCEAgent udp4 -p 8888 > "$KAYIT/xrce_agent.log" 2>&1 &
PIDS="$PIDS $!"
( cd "$PX4_DIR" && PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=x500_gimbal PX4_GZ_WORLD=$WORLD PX4_GZ_STANDALONE=1 \
    PX4_UXRCE_DDS_NS=uav_1 PX4_GZ_MODEL_POSE="$DOGUS,0,0,0" PX4_PARAM_EKF2_DECL_TYPE=0 \
    PX4_PARAM_NAV_DLL_ACT=0 PX4_PARAM_COM_RCL_EXCEPT=4 \
    exec ./build/px4_sitl_default/bin/px4 -d ) > "$KAYIT/px4.log" 2>&1 &
PIDS="$PIDS $!"

echo "[3/5] Kopru: /clock + mesafe sensorleri (/uav_1/mesafe/{asagi,ileri,yatay,yukari})..."
MES="/world/$WORLD/model/x500_gimbal_0/link/mesafe_link/sensor"
ARGS=("/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock")
REMAP=()
for y in asagi ileri yatay yukari; do
    ARGS+=("$MES/mesafe_$y/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan")
    REMAP+=(-r "$MES/mesafe_$y/scan:=/uav_1/mesafe/$y")
done
ros2 run ros_gz_bridge parameter_bridge "${ARGS[@]}" --ros-args "${REMAP[@]}" > "$KAYIT/kopru.log" 2>&1 &
PIDS="$PIDS $!"

# Sensor kapisi: mesafe verisi ROS'a gelmiyorsa drone kor ucmasin
SENSOR_OK=0
for _ in $(seq 30); do
    timeout 4 ros2 topic echo --once /uav_1/mesafe/yatay sensor_msgs/msg/LaserScan > /dev/null 2>&1 && { SENSOR_OK=1; break; }
done
if [ $SENSOR_OK != 1 ]; then
    echo "[x] /uav_1/mesafe/yatay verisi gelmiyor (Gazebo sensorleri render edilmiyor?): test durduruldu."
    echo "    gazebo.log: $KAYIT/gazebo.log"
    exit 1
fi
echo "      mesafe sensorleri yayinda."
echo "[4/5] drone_mission (suru modu kapali, hover 15 m, sahte UGV /test_ugv/*, otomatik inis kapali)..."
ros2 run move_drone drone_mission --ros-args -r __node:=drone_mission_engel_testi \
    -p hover_height:=15.0 -p px4_namespace:=/uav_1 -p target_system:=1 \
    -p ugv_fix_topic:=/test_ugv/fix -p ugv_odom_topic:=/test_ugv/odom \
    -p hover_offset_right:=0.0 -p hover_offset_forward:=0.0 -p auto_landing:=false \
    -p "range_topics:=[/uav_1/mesafe/asagi, /uav_1/mesafe/ileri, /uav_1/mesafe/yatay, /uav_1/mesafe/yukari]" \
    > "$KAYIT/drone_mission.log" 2>&1 &
PIDS="$PIDS $!"

echo "[5/5] Senaryo (engel_testi.py): GECIS sonra ALCALMA. Kayit: $KAYIT"
ASAMA_ARG=""
[ "${ASAMA:-}" = gecis ] && ASAMA_ARG="--alcalma-sure 0"     # GECIS bitince biter
[ "${ASAMA:-}" = alcalma ] && ASAMA_ARG="--sure 0"            # UGV bastan agacin altinda
python3 -u "$WS/engel_testi.py" --kayit "$KAYIT" --agac-noktalari "$AGAC_NOKTALARI" $ASAMA_ARG 2>&1 | tee "$KAYIT/senaryo.log"
echo "------------------------------------------------------"
echo "drone_mission engel olaylari:"
grep -E "ENGEL|engel" "$KAYIT/drone_mission.log" | sed 's/^\[[^]]*\] \[[^]]*\] //' | head -30
