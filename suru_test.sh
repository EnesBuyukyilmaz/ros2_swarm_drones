#!/bin/bash
# =====================================================================
# SURU FORMASYON TESTI: tek komut, gerisi otonom.
#
#   ./suru_test.sh
#   HIZ=3 SEKIL=line ./suru_test.sh      # ayarlar komut satirindan da degistirilebilir
#
# Ne yapar:
#   1) Gazebo (baylands) + MicroXRCEAgent + PX4'ler:
#        uav_1   = gimballi x500, LIDER     (LIDER_KONUMU'nda dogar)
#        uav_2.. = gimballi x500, takipciler (TAKIPCI_KONUMLARI, suru_px4.sh ile)
#   2) Her drone icin bir formation_agent (formation.launch.py) ve test akisi (suru_test.py)
#   3) takeoff -> formation -> go: lider ROTA'yi HIZ ile izler, takipciler formasyonu
#      koruyarak lideri izler -> rota bitince home: herkes kalkis noktasinin ustune doner
#      (kademeli irtifada) -> land: kalktigi yere dikey iner -> simulasyon kapanir
#   4) Sonuc grafigi MATLAB'da acilir (formation.plotGazeboRun).
#      Kayitlar: suru_kayit/<tarih_saat>/ (durum.csv, olaylar.csv, test.json, loglar)
# CTRL+C: her seyi kapatir.
# Not: baslat.sh ile ayni anda calismaz (once onu kapatin).
# =====================================================================

# ------------------------- TEST AYARLARI -------------------------
# Liderin rotasi: x1,y1, x2,y2, ... [m], liderin kalkis noktasina gore (x dogu, y kuzey).
# Varsayilan: once yol boyunca kuzey-kuzeybatiya (V'nin kanatlari yola dik acilir, takipciler
# slotlarina caprazlamadan gider), saat yonunde bir tur, kalkis noktasinda biter.
# Inis rotanin sonunda degil, her drone'un kendi kalkis noktasinda (yolda) yapilir.
ROTA="${ROTA:-0,0, -18,36, 42,36, 42,-4, 0,0}"
HIZ="${HIZ:-2.0}"                # liderin rota hizi [m/s] (donuslerde dis taraftaki takipci daha hizli gider; <= 3 onerilir)
IRTIFA="${IRTIFA:-30}"           # ucus irtifasi [m] (baylands agaclari en fazla ~27 m)
SEKIL="${SEKIL:-V}"              # formasyon sekli: V | line | column | circle
ARALIK="${ARALIK:-5}"            # komsu slotlar arasi mesafe [m]
KOSE="${KOSE:-12}"               # rota koselerinin yay yaricapi [m]
GRAF="${GRAF:-wing}"              # iletisim grafi: wing (V kanatlari) | line | ring | complete
# Dogus noktalari, Gazebo x,y [m]: hepsi yolun ustunde, yol yonunde 2'ser m arayla
# (yol baslangic noktasinda kuzey-kuzeybatidan guney-guneydoguya uzanir; kenarlarinda kaldirim var).
LIDER_KONUMU="0,-2"              # uav_1 (gimballi lider): UGV'nin (0,0) 2 m sagi
TAKIPCI_KONUMLARI=("0.9,-3.8" "1.8,-5.6" "2.7,-7.4" "3.6,-9.2")  # uav_2..uav_5; drone sayisi = 1 + bu liste
QGC="${QGC:-1}"                  # 1: QGroundControl da acilsin (gerekli: PX4 NAV_DLL_ACT=2, yer istasyonu yoksa arm olmuyor)
GRAFIK="${GRAFIK:-1}"            # 1: test sonunda MATLAB grafigi acilsin
# -----------------------------------------------------------------

WS="$HOME/ros2_swarm_drones_ws"
PX4_DIR="$HOME/PX4-Autopilot"
MATLAB_BIN=/usr/local/MATLAB/R2026a/bin/matlab
ASDF="${ASDF:-$WS/matlab}"                 # MATLAB inis planlayicisi (bu depoda; eski yer: ~/Downloads/asdf-master/asdf)
WORLD=baylands
N=$((1 + ${#TAKIPCI_KONUMLARI[@]}))
ROTA=$(echo "$ROTA" | tr -d ' ')
KAYIT="$WS/suru_kayit/$(date +%Y-%m-%d_%H-%M-%S)"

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
    echo "[x] Acik bir simulasyon var (PX4 / Gazebo). Once onu kapatin (baslat.sh terminalinde CTRL+C)."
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

# ---- kapatma: test bitince, hata olunca ya da CTRL+C'de ----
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
    disown -a 2>/dev/null          # zorla kapatilan surecler icin "Killed" bildirimi basilmasin
    echo "[*] Simulasyon kapatiliyor..."
    dur "$FORM_PID" "formation agent'lari" 5
    pkill -9 -f "lib/move_drone/formation_agent" 2>/dev/null
    pkill -9 -f "swarm_clock_bridge" 2>/dev/null
    dur "$SURU_PID" "takipci PX4'ler" 6
    dur "$PX4_PID" "uav_1 PX4" 5
    pkill -9 -x px4 2>/dev/null
    dur "$AGENT_PID" "MicroXRCEAgent" 3
    if [ -n "$QGC_PID" ]; then
        dur "$QGC_PID" "QGroundControl" 6
        pkill -f QGroundControl 2>/dev/null
    fi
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
trap 'echo; echo "[!] CTRL+C: test iptal ediliyor"; exit 130' INT TERM

mkdir -p "$KAYIT"
echo "=== Suru formasyon testi: $N gimballi drone (lider uav_1), sekil $SEKIL, aralik $ARALIK m, graf $GRAF ==="
echo "    lider hizi $HIZ m/s, irtifa $IRTIFA m, rota (kalkis noktasina gore): $ROTA"
echo "    kayit klasoru: $KAYIT"

# ---- 1) Gazebo ----
echo "[1/5] Gazebo ($WORLD) aciliyor..."
( cd "$PX4_DIR/Tools/simulation/gz" && exec python3 simulation-gazebo --world $WORLD ) > "$KAYIT/gazebo.log" 2>&1 &
GZ_PID=$!
for _ in $(seq 90); do
    gz service -l 2>/dev/null | grep -q "^/world/$WORLD/create$" && break
    kill -0 "$GZ_PID" 2>/dev/null || { echo "[x] Gazebo kapandi (log: $KAYIT/gazebo.log)"; exit 1; }
    sleep 1
done
gz service -l 2>/dev/null | grep -q "^/world/$WORLD/create$" || { echo "[x] Gazebo 90 s icinde acilmadi"; exit 1; }

# ---- 2) PX4'ler ----
echo "[2/5] MicroXRCEAgent ve PX4'ler (uav_1 $LIDER_KONUMU, takipciler ${TAKIPCI_KONUMLARI[*]})..."
MicroXRCEAgent udp4 -p 8888 > "$KAYIT/xrce_agent.log" 2>&1 &
AGENT_PID=$!
# uav_1: baslat.sh'taki ile ayni ayarlar (EKF2_DECL_TYPE=0: Gazebo manyetik alani, ayrinti baslat.sh'ta).
# Gazebo kamerasi lideri biraz geriden ve yukaridan izlesin ki formasyon gorunsun.
( cd "$PX4_DIR" && PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=x500_gimbal PX4_GZ_WORLD=$WORLD PX4_GZ_STANDALONE=1 \
    PX4_UXRCE_DDS_NS=uav_1 PX4_GZ_MODEL_POSE="$LIDER_KONUMU,0.25,0,0,0" PX4_PARAM_EKF2_DECL_TYPE=0 \
    PX4_GZ_FOLLOW_OFFSET_X=-16 PX4_GZ_FOLLOW_OFFSET_Y=-16 PX4_GZ_FOLLOW_OFFSET_Z=14 \
    exec ./build/px4_sitl_default/bin/px4 -d ) > "$KAYIT/px4_uav_1.log" 2>&1 &
PX4_PID=$!
sleep 5
"$WS/suru_px4.sh" "${TAKIPCI_KONUMLARI[@]}" > "$KAYIT/px4_takipciler.log" 2>&1 &
SURU_PID=$!
if [ "$QGC" = 1 ]; then
    ( cd "$HOME/Downloads" && exec ./QGroundControl-x86_64.AppImage ) > /dev/null 2>&1 &
    QGC_PID=$!
fi

# ---- 3) formation agent'lari ----
echo "[3/5] formation_agent'lar baslatiliyor..."
ros2 launch move_drone formation.launch.py n:=$N leader:=1 graph:=$GRAF shape:=$SEKIL altitude:=$IRTIFA spacing:=$ARALIK \
    leader_speed:=$HIZ route:=$ROTA corner_radius:=$KOSE > "$KAYIT/agentlar.log" 2>&1 &
FORM_PID=$!

# ---- 4) otonom test akisi ----
echo "[4/5] Test akisi (otonom; izlemek icin Gazebo penceresine bakin)"
python3 -u "$WS/suru_test.py" --kayit "$KAYIT" --n $N --leader 1 --graph "$GRAF" --shape "$SEKIL" \
    --spacing "$ARALIK" --altitude "$IRTIFA" --speed "$HIZ" --route "$ROTA" --corner-radius "$KOSE" \
    --dogus "$LIDER_KONUMU ${TAKIPCI_KONUMLARI[*]}" \
    2>&1 | tee "$KAYIT/test.log"
SONUC=${PIPESTATUS[0]}

# ---- 5) kapat, sonuc grafigi ----
echo "[5/5] Test bitti."
kapat
trap - EXIT INT TERM
if [ "$GRAFIK" = 1 ] && [ -s "$KAYIT/test.json" ] && [ -x "$MATLAB_BIN" ]; then
    echo "Sonuc grafigi MATLAB'da aciliyor (~20 s); grafik penceresini kapatinca betik biter."
    "$MATLAB_BIN" -batch "addpath('$ASDF'); formation.plotGazeboRun('$KAYIT', true)"
fi
echo "Kayitlar: $KAYIT"
exit "$SONUC"
