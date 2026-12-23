#!/bin/bash
# Kullanim:
#   ./baslat.sh          iniş sistemi (uav_1 + UGV + MATLAB iniş sunucusu)
#   ./baslat.sh suru     sürü: MATLAB iniş sunucusu yerine ek drone'lar (suru_px4.sh: uav_2..uav_5, gimballi)
MOD="${1:-inis}"

# --- ÖZEL KAPATMA FONKSİYONU ---
# Kapatma sırası önemli: MATLAB -> QGC -> PX4 -> Agent -> Clearpath -> Gazebo.
# Gazebo en sonda, çünkü PX4 ve spawn edilen modeller ona bağlı; önce o
# ölürse diğerleri kilitlenip zombi kalıyor.
kill_and_wait() {
    local pid=$1 isim=$2 sure=${3:-5}
    [ -z "$pid" ] && return
    kill -0 "$pid" 2>/dev/null || return
    echo "    -> $isim kapatılıyor (pid $pid)..."
    kill -TERM "$pid" 2>/dev/null
    for _ in $(seq "$sure"); do
        kill -0 "$pid" 2>/dev/null || return
        sleep 1
    done
    echo "    -> $isim yanıt vermedi, zorla kapatılıyor."
    kill -9 "$pid" 2>/dev/null
}

cleanup() {
    trap '' INT TERM   # kapatma sırasında ikinci bir CTRL+C araya girmesin
    echo -e "\n[!] CTRL+C algılandı. Sistemler sırayla kapatılıyor..."

    echo "[1/6] MATLAB iniş sunucusu"
    # Ayrı bir gnome-terminal penceresinde; komut satırıyla kapatıyoruz.
    pkill -TERM -f "landing.runServer" 2>/dev/null
    sleep 2
    pkill -9 -f "landing.runServer" 2>/dev/null

    echo "[2/6] QGroundControl"
    kill_and_wait "$QGC_PID" "QGroundControl" 5
    pkill -f QGroundControl 2>/dev/null

    echo "[3/6] PX4 SITL"
    # PX4 ayrı bir gnome-terminal penceresinde; isimle kapatıyoruz.
    pkill -TERM -x px4 2>/dev/null
    sleep 3
    pkill -9 -x px4 2>/dev/null

    echo "[4/6] MicroXRCE-DDS Agent"
    kill_and_wait "$AGENT_PID" "MicroXRCEAgent" 3
    pkill -9 -x MicroXRCEAgent 2>/dev/null

    echo "[5/6] Clearpath spawn"
    kill_and_wait "$CLEARPATH_PID" "clearpath_gz" 5

    echo "[6/6] Gazebo"
    kill_and_wait "$GAZEBO_PID" "Gazebo" 8
    pkill -9 -f simulation-gazebo 2>/dev/null
    killall -9 gz 2>/dev/null
    killall -9 gzserver 2>/dev/null
    killall -9 ruby 2>/dev/null

    echo "[✔] Tüm sistemler sırayla sonlandırıldı!"
    exit 0
}

# Terminal kapatıldığında veya CTRL+C yapıldığında cleanup fonksiyonunu çalıştır:
trap cleanup EXIT INT TERM
# -------------------------------

# Hibrit grafik (PRIME on-demand): Gazebo (kameralar + GUI), RViz ve digerleri NVIDIA'da render
# etsin; aksi halde hepsi dahili AMD GPU'da calisir ve RTF duser.
if nvidia-smi -L >/dev/null 2>&1; then
    export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
    export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
else
    echo "[!] NVIDIA surucusu calismiyor (nvidia-smi): Gazebo ve RViz dahili GPU'da render edecek, RTF dusuk olur."
fi

echo "1. Gazebo simülasyonu başlatılıyor..."
cd ~/PX4-Autopilot/Tools/simulation/gz
python3 simulation-gazebo --world baylands > /dev/null 2>&1 &
GAZEBO_PID=$!
sleep 5

echo "2. Clearpath robotu spawn ediliyor..."
cd ~/clearpath_ws && source install/setup.bash && ros2 launch clearpath_gz robot_spawn.launch.py world:=baylands > /dev/null 2>&1 &
CLEARPATH_PID=$!
sleep 5

echo "3. PX4 SITL başlatılıyor (Yeni Terminal Penceresinde)..."
# gnome-terminal ile yeni pencere açıp, işlemleri orada başlatıyoruz. 
# 'exec bash' komutu, PX4 kapansa bile o terminalin ekranda kalmasını sağlar (hata okumak için faydalıdır).
# Drone, UGV'nin (0,0, doguya bakar) 2 m sagina (y = -2) konur; ayni noktada dogarsa UGV'nin icine giriyor.
# Manyetik deklinasyon: Gazebo'nun (gz-sim 8) manyetometresi baylands'te deklinasyonu -18.2 derece
# gosteriyor (olculdu), PX4'un tablosu +12.8 diyor -> EKF yonu ~31 derece sapik oluyordu.
# Bu PX4 surumu sabit deklinasyon parametresine izin vermiyor (EKF2_MAG_DECL'i WMM ile ezer);
# DECL_TYPE=0 deklinasyonu 0 alir, sapma ~18 dereceye iner. Tam duzeltme PX4 kaynak yamasi ister.
PX4_DEKLINASYON="PX4_PARAM_EKF2_DECL_TYPE=0"
gnome-terminal -- bash -c "cd ~/PX4-Autopilot && PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=x500_gimbal PX4_GZ_WORLD=baylands PX4_GZ_STANDALONE=1 PX4_UXRCE_DDS_NS=uav_1 PX4_GZ_MODEL_POSE=0,-2,0.25,0,0,0 $PX4_DEKLINASYON ./build/px4_sitl_default/bin/px4; exec bash"
sleep 5

echo "4. MicroXRCE-DDS Agent başlatılıyor (PX4 <-> ROS 2 köprüsü)..."
MicroXRCEAgent udp4 -p 8888 > /dev/null 2>&1 &
AGENT_PID=$!
sleep 2

echo "5. QGroundControl başlatılıyor..."
cd ~/Downloads/ && ./QGroundControl-x86_64.AppImage > /dev/null 2>&1 &
QGC_PID=$!

if [ "$MOD" = "suru" ]; then
    echo "6. Sürü: ek PX4 instance'ları başlatılıyor (Yeni Terminal Penceresinde)..."
    gnome-terminal --title="Sürü PX4 (uav_2..uav_5)" -- bash -c "cd ~/ros2_swarm_drones_ws && ./suru_px4.sh; exec bash"
    echo "------------------------------------------------------"
    echo "Sürü modu. ROS 2 tarafı (/clock köprüsü + formasyon agent'ları tek komut):"
    echo "    ros2 launch move_drone formation.launch.py"
    echo "Komutlar: ros2 topic pub --once /swarm/command std_msgs/msg/String \"{data: takeoff}\""
    echo "          (sonra formation, go, shape line, hold, land)"
    echo "Kapatmak için bu terminalde CTRL+C."
    echo "------------------------------------------------------"
    wait
    exit 0
fi

echo "6. MATLAB iniş sunucusu başlatılıyor (Yeni Terminal Penceresinde)..."
# landing.runServer: AprilTag + Nav2 yolu -> optimizer -> /landing/trajectory.
# Hazır olması 1-2 dk sürer ("landing server hazir" satırı); iniş aktif
# olana kadar bekler, UGV yolun sonuna gelince koşunun grafiğini açar.
MATLAB_BIN=/usr/local/MATLAB/R2026a/bin/matlab
LANDING_DIR="${ASDF:-$HOME/ros2_swarm_drones_ws/matlab}"
if [ -x "$MATLAB_BIN" ] && [ -d "$LANDING_DIR" ]; then
    gnome-terminal --title="MATLAB iniş sunucusu" -- bash -c "cd '$LANDING_DIR' && '$MATLAB_BIN' -batch 'addpath(pwd); landing.runServer()'; exec bash"
else
    echo "    -> MATLAB ($MATLAB_BIN) ya da $LANDING_DIR bulunamadı, iniş sunucusu atlandı."
fi

echo "------------------------------------------------------"
echo "Tüm sistemler başlatıldı!"
echo "PX4 çıktılarını görebilmeniz için yepyeni bir terminal penceresi açıldı."
echo "MATLAB iniş sunucusu da ayrı bir pencerede (hazır olması 1-2 dk sürer)."
echo "Şimdi ROS 2 tarafını başlatın:"
echo "    ros2 launch move_drone sistem.launch.py"
echo "Simülasyonu tamamen kapatmak için İLK BAŞLATTIĞINIZ bu terminalde CTRL+C yapmalısınız."
echo "------------------------------------------------------"

wait

# --- ROS 2 tarafı artık tek komut ---
# ros2 launch move_drone sistem.launch.py
# İsteğe bağlı argümanlar:
#   use_rviz:=false  use_rqt:=false  use_drone:=true  z_location:=-9.0

#tagi kuculttun unutma
#param set EKF2_MAG_CHECK 0
#ekf2 stop
#ekf2 start
# ros2 run move_drone move_drone --ros-args -p z_location:=-7.0
# ros2 run ros_gz_bridge parameter_bridge   /model/x500_gimbal_0/command/gimbal_roll@std_msgs/msg/Float64@gz.msgs.Double   /model/x500_gimbal_0/command/gimbal_pitch@std_msgs/msg/Float64@gz.msgs.Double   /model/x500_gimbal_0/command/gimbal_yaw@std_msgs/msg/Float64@gz.msgs.Double