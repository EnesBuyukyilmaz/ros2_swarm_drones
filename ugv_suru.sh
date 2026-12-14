#!/bin/bash
# =====================================================================
# UGV SURUSU: 3 Clearpath A200 formasyonda. Lider RViz'den (Nav2 Goal) surulur, takipciler izler.
#
#   ./ugv_suru.sh
#
# Araclar (ayni robot, farkli namespace ve pad tag'i):
#   a200_0000  lider     tag36h11 ID 0   ~/clearpath/robot.yaml        Nav2 ile
#   a200_0001  takipci   tag36h11 ID 1   ~/clearpath_a200_0001/        liderin 2 m arkasi, 1 m solu
#   a200_0002  takipci   tag36h11 ID 2   ~/clearpath_a200_0002/        liderin 2 m arkasi, 1 m sagi
# Takipciler: ugv_formation_agent (Kanayama izleme kontrolcusu), liderin global odometrisinden slot.
# Her aracin lokalizasyonu ayri (EKF + navsat, ayni datum: hepsinin 'map'i Gazebo dunyasi).
# RViz (gorev.rviz): 'Nav2 Goal' ile lidere hedef verin; araclar, tag ID'leri, izler ve takipcilerin
#   olmasi gereken slot noktalari (sari) 'Suru' katmaninda.
# CTRL+C: her seyi kapatir. Kayitlar: suru_kayit/ugv_<tarih_saat>/
# Not: baslat.sh, gorev.sh ve suru_test.sh ile ayni anda calismaz.
# =====================================================================

# ------------------------- AYARLAR -------------------------
ARKA="${ARKA:--2.0}"          # takipciler liderin govde frame'inde x [m] (eksi: arkasinda)
YAN="${YAN:-1.0}"             # takipciler liderin +-YAN m solunda / saginda
# Baslangic yonu 0 (doguya) OLMALI: Gazebo IMU'su yonu dunyaya gore degil aracin dogdugu yone gore
# veriyor; baska acida dogan aracin EKF'teki (map) yonu o aci kadar kayar, Nav2 ve takipciler sasar.
LIDER_YAW=0.0
# -----------------------------------------------------------

WS="$HOME/ros2_swarm_drones_ws"
PX4_DIR="$HOME/PX4-Autopilot"
WORLD=baylands
KAYIT="$WS/suru_kayit/ugv_$(date +%Y-%m-%d_%H-%M-%S)"

source /opt/ros/jazzy/setup.bash
source "$HOME/px4_ros2_ws/install/setup.bash"
source "$WS/install/setup.bash"

# Hibrit grafik (PRIME on-demand): Gazebo (kameralar + GUI), RViz ve digerleri NVIDIA'da render
# etsin; aksi halde hepsi dahili AMD GPU'da calisir ve RTF duser.
if nvidia-smi -L >/dev/null 2>&1; then
    export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
    export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
else
    echo "[!] NVIDIA surucusu calismiyor (nvidia-smi): Gazebo ve RViz dahili GPU'da render edecek, RTF dusuk olur."
fi

if pgrep -x px4 >/dev/null || pgrep -f "^gz sim" >/dev/null; then
    echo "[x] Acik bir simulasyon var (Gazebo / PX4). Once onu kapatin."
    exit 1
fi
# onceki bir kosudan kapanmadan kalan surecler: ayni ROS aginda ikinci saat koprusu, ayni isimli
# Nav2 / EKF / twist_mux dugumleri yeni kosuyu bozar (or. EKF saat bekler, RViz'de 'map' olmaz).
# Eski bir kopru Gazebo'da /clock'u ilan ettiyse Gazebo kendi kok /clock'unu hic yayinlamaz.
ESKI="__ns:=/a200_000|lib/move_drone/|ros_gz_bridge/parameter_bridge|clearpath_generator_common|apriltag_ros/apriltag_node|landing\.runServer"
if pgrep -f -- "$ESKI" >/dev/null; then
    echo "[x] Onceki bir kosudan kalan surecler acik:"
    pgrep -af -- "$ESKI" | cut -c1-110 | sed 's/^/      /'
    echo "    Kapatip tekrar calistirin:  pkill -f -- '$ESKI'"
    exit 1
fi
fastdds shm clean > /dev/null 2>&1 || true    # kapanmis sureclerin DDS paylasimli bellek dosyalari

# takipci baslangic konumlari: liderin (0,0) slotlari
read -r X1 Y1 X2 Y2 <<< "$(python3 -c "
import math; c, s = math.cos($LIDER_YAW), math.sin($LIDER_YAW)
for oy in ($YAN, -$YAN): print(f'{c*($ARKA) - s*oy:.3f} {s*($ARKA) + c*oy:.3f}', end=' ')")"

dur() {   # dur PID ad [bekleme_s]: once TERM, yanit yoksa KILL
    local pid=$1 ad=$2 sure=${3:-5}
    [ -z "$pid" ] && return
    kill -0 "$pid" 2>/dev/null || return
    kill -TERM "$pid" 2>/dev/null
    for _ in $(seq $((sure * 4))); do
        kill -0 "$pid" 2>/dev/null || return
        sleep 0.25
    done
    echo "    -> $ad yanit vermedi, zorla kapatiliyor"
    kill -9 "$pid" 2>/dev/null
}

KAPANDI=0
kapat() {
    [ "$KAPANDI" = 1 ] && return
    KAPANDI=1
    trap '' INT TERM
    disown -a 2>/dev/null
    echo "[*] Simulasyon kapatiliyor..."
    dur "$TAIL_PID" "log" 1
    dur "$RVIZ_PID" "suru_rviz" 2
    for p in $AGENT_PIDS; do dur "$p" "ugv_formation_agent" 3; done
    pkill -f "lib/move_drone/ugv_formation_agent" 2>/dev/null
    for p in $LOC_PIDS; do dur "$p" "lokalizasyon" 5; done
    dur "$SISTEM_PID" "sistem.launch.py" 8
    for p in $UGV_PIDS; do dur "$p" "Clearpath spawn" 5; done
    dur "$GZ_PID" "Gazebo" 8
    pkill -TERM -f "^gz sim" 2>/dev/null
    sleep 1
    pkill -9 -f "^gz sim" 2>/dev/null
    # kapanisi takilan dugumler (DDS'te kilitlenen surecler SIGTERM'e yanit vermez): 3 s sonra zorla
    if pgrep -f -- "$ESKI" >/dev/null; then
        pkill -TERM -f -- "$ESKI" 2>/dev/null
        sleep 3
        if pgrep -f -- "$ESKI" >/dev/null; then
            echo "    -> yanit vermeyen $(pgrep -fc -- "$ESKI") surec zorla kapatiliyor"
            pkill -9 -f -- "$ESKI" 2>/dev/null
        fi
    fi
    echo "[*] Simulasyon kapandi."
}
trap kapat EXIT
trap 'echo; echo "[!] CTRL+C: kapatiliyor"; exit 130' INT TERM

mkdir -p "$KAYIT"
echo "=== UGV SURUSU: lider a200_0000 (tag 0), takipciler a200_0001 (tag 1, sol) ve a200_0002 (tag 2, sag) ==="
echo "    formasyon: takipciler liderin ${ARKA#-} m arkasinda, $YAN m solunda / saginda | kayit: $KAYIT"

echo "[1/5] Gazebo ($WORLD) aciliyor..."
( cd "$PX4_DIR/Tools/simulation/gz" && exec python3 simulation-gazebo --world $WORLD ) > "$KAYIT/gazebo.log" 2>&1 &
GZ_PID=$!
for _ in $(seq 90); do
    gz service -l 2>/dev/null | grep -q "^/world/$WORLD/create$" && break
    kill -0 "$GZ_PID" 2>/dev/null || { echo "[x] Gazebo kapandi (log: $KAYIT/gazebo.log)"; exit 1; }
    sleep 1
done
gz service -l 2>/dev/null | grep -q "^/world/$WORLD/create$" || { echo "[x] Gazebo 90 s icinde acilmadi"; exit 1; }

# Takipcilerin launch dosyalari sistem Clearpath paketleriyle uretilir: ~/clearpath_ws'teki clearpath_config
# sistemdeki launch ureticisinden eski (spawn icindeki uretim 'ptu' modulu yuzunden dusuyor).
for ns in a200_0001 a200_0002; do
    env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "source /opt/ros/jazzy/setup.bash && \
        ros2 run clearpath_generator_gz generate_launch -s $HOME/clearpath_$ns" > "$KAYIT/uretim_$ns.log" 2>&1 \
        || { echo "[x] $ns launch dosyalari uretilemedi (log: $KAYIT/uretim_$ns.log)"; exit 1; }
done

echo "[2/5] UGV'ler spawn ediliyor: a200_0000 (0,0), a200_0001 ($X1,$Y1), a200_0002 ($X2,$Y2)..."
UGV_PIDS=""
for spec in "$HOME/clearpath/:0.0:0.0:0000" "$HOME/clearpath_a200_0001/:$X1:$Y1:0001" "$HOME/clearpath_a200_0002/:$X2:$Y2:0002"; do
    IFS=: read -r setup x y id <<< "$spec"
    ( source "$HOME/clearpath_ws/install/setup.bash" && exec ros2 launch clearpath_gz robot_spawn.launch.py \
        world:=$WORLD setup_path:=$setup x:=$x y:=$y yaw:=$LIDER_YAW ) > "$KAYIT/spawn_$id.log" 2>&1 &
    UGV_PIDS="$UGV_PIDS $!"
    sleep 8
done

echo "[3/5] Lider: sistem.launch.py (lokalizasyon, Nav2, RViz); takipciler: lokalizasyon..."
ros2 launch move_drone sistem.launch.py use_drone:=false use_rqt:=false use_rviz:=true rviz_config:=gorev.rviz \
    > "$KAYIT/sistem.log" 2>&1 &
SISTEM_PID=$!
LOC_PIDS=""
for ns in a200_0001 a200_0002; do
    ros2 launch move_drone ugv_localization.launch.py namespace:=$ns > "$KAYIT/lokalizasyon_$ns.log" 2>&1 &
    LOC_PIDS="$LOC_PIDS $!"
done

echo "[4/5] Takipcilerin formasyon kontrolculeri..."
AGENT_PIDS=""
# baslangic formasyonunun tamami: ajanlar yer atamasini (auto_assign) bununla da yapabilir; calisirken
# RViz'deki 'UGV Formasyon' paneliyle degisir (/ugv_suru/formasyon). Carpisma onleyici ajanda hep acik.
FX=$(printf '%.2f' "$ARKA"); FY=$(printf '%.2f' "$YAN")
UGV_FORM=(-p "formation_names:=[a200_0001, a200_0002]" -p "formation_x:=[$FX, $FX]" -p "formation_y:=[$FY, -$FY]")
ros2 run move_drone ugv_formation_agent --ros-args -r __ns:=/a200_0001 -p offset_x:=$ARKA -p offset_y:=$YAN \
    -p "others:=[/a200_0000, /a200_0002]" "${UGV_FORM[@]}" > "$KAYIT/takipci_a200_0001.log" 2>&1 &
AGENT_PIDS="$AGENT_PIDS $!"
ros2 run move_drone ugv_formation_agent --ros-args -r __ns:=/a200_0002 -p offset_x:=$ARKA -p offset_y:=-$YAN \
    -p "others:=[/a200_0000, /a200_0001]" "${UGV_FORM[@]}" > "$KAYIT/takipci_a200_0002.log" 2>&1 &
AGENT_PIDS="$AGENT_PIDS $!"
python3 -u "$WS/suru_rviz.py" --n 0 --ugv a200_0000,a200_0001,a200_0002 --ugv-offsets="$ARKA:$YAN;$ARKA:-$YAN" \
    --ros-args -r /tf:=/a200_0000/tf > "$KAYIT/rviz.log" 2>&1 &
RVIZ_PID=$!

echo "[5/5] Hazir olmasi ~30 s (Nav2). Sonra RViz'de 'Nav2 Goal' ile lidere (a200_0000) hedef verin."
echo "------------------------------------------------------"
echo "Takipcilerin durumu asagida (slota uzaklik, hizlar). Kapatmak icin CTRL+C."
echo "------------------------------------------------------"
sleep 15
tail -n 0 -F "$KAYIT/takipci_a200_0001.log" "$KAYIT/takipci_a200_0002.log" 2>/dev/null \
    | grep --line-buffered -E "\[(formasyonda|slota gidiyor|hizalaniyor|slotta bekliyor)\]|yakinda|eski" \
    | sed -u -E 's/^\[INFO\] \[[0-9.]+\] \[([^].]*)\.[^]]*\]: /\1: /; s/^\[WARN\] \[[0-9.]+\] \[([^].]*)\.[^]]*\]: /\1 UYARI: /' &
TAIL_PID=$!
wait $TAIL_PID
