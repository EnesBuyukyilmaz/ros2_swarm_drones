#!/bin/bash
# =====================================================================
# ANA SENARYO: drone surusu + UGV surusu + bataryaya gore inisler. Tek komut, gerisi otonom.
#
# UGV surusu (ugv_suru.sh ile ayni): 3 Clearpath A200, ayni robot, farkli pad tag'i:
#   a200_0000 lider (tag 0, Nav2), a200_0001 (tag 1) liderin UGV_ARKA m arkasi UGV_YAN m solu,
#   a200_0002 (tag 2) ayni mesafede sagi; takipciler ugv_formation_agent ile.
#
#   ./gorev.sh                                   # UGV'ye hedef RViz'den ('Nav2 Goal') verilir
#   UGV_HEDEF="-101.9,-15.9,180" ./gorev.sh      # hedef otomatik (RViz'siz deneme)
#   BATARYA="45,62,33,58,70" ./gorev.sh          # bataryalar elle (uav_1..uav_5); bos: rastgele %30-70
#   TOHUM=42 ./gorev.sh                          # ayni rastgele bataryalar (tekrar icin)
#
#   ./gorev.sh serial                            # inis modu (varsayilan: paralel); ya da INIS_MODU=serial
#
# Batarya ve inis plani (basta belli, ekrana yazilir): inise musait UGV sayisi (3) kadar drone
#   iner: bataryasi en dusuk olanlar; en dusuk batarya lider UGV'ye, sonrakiler a200_0001 ve
#   a200_0002'ye (herhangi bir drone herhangi bir UGV'ye inebilir). Takipci UGV'ye inis lidere
#   iniyormus gibi yapilir: liderin yolu/hizi/GPS'i + takipcinin ofseti (tag'den).
#   Inis modu (INIS_MODU ya da 1. arguman). Iki modda da inenlerin hepsi ayni anda ayrilir ve
#   alcalir; 15 m'deki bekleme noktalari UGV'lerden disari GOZLEM_ACIKLIGI (3 m) kaydirilir (lider
#   UGV'nin onu, takipcilerin solu/sagi): pad'ler ~2 m arali, drone'lar ust uste binmesin.
#     paralel (varsayilan): inisler de ayni anda. Bir inis konvoyu durdurunca digerleri duran
#       pad'e iner (drone_mission auto_landing_min_ugv_speed -1).
#     serial: inisler sira sira (en dusuk batarya once); sirasi gelmeyenler 15 m'de UGV'yi izleyerek
#       bekler, bir onceki inince siradaki (UGV yeniden hareket edince) iner.
#   Her inen drone'un kendi drone_mission'i ve kendi MATLAB inis sunucusu (ayri pencere) var;
#   butun drone'larin kamerasi alinir (/uav_<i>/image_raw; inenler 30 Hz, digerleri 15 Hz), inenlerde AprilTag (/uav_<i>/detections).
#
# Durum makinesi (suru_gorev.py):
#   HAZIRLIK (yalnizca drone'lar) -> KALKIS -> FORMASYON: drone'lar UGV'den ~530 m (DOGUS=yakin: ~100 m) uzakta,
#      her seyden bagimsiz kalkar, 40 m'de V formasyonu kurar
#   -> BEKLEME: formasyon havada asili bekler; RViz'de 'Nav2 Goal' ile UGV'ye hedef verin
#   -> UGV harekete gecince YAKLASMA (durum 1): suru UGV'den gelen GPS'e yonelir (en fazla
#      YAKLASMA_HIZI = 8 m/s), 40 m'de. Suru UGV'ye ALCALMA_MESAFESI (100 m) kalinca:
#   -> INISLER: inen her drone formasyondan ayrilir, UGV'sinin (bekleme noktasinin) 15 m ustune
#      alcalir, GPS'ini izler, tag'ini arar (kalanlar gerekirse yeni lider secer, formasyonu yeniden
#      kurar); tag gorulunce drone_mission'a devredilir (INIS_BEKLE -> INIS_TAKIP [MATLAB] ->
#      SON_YAKLASMA -> KONMA -> INDI). Paralelde hepsi birlikte; serial'de sira sira (bir onceki
#      INDI olunca siradaki)
#   -> YENI_LIDER -> ESKORT: kalan drone'lar UGV'ye 40 m'den eslik eder; GOREV TAMAM
#   UGV'nin yolu inislere yetmeli: paralelde ~150 m+, serial'de ~250 m+ uzaga hedef verin.
# RViz (gorev.rviz): UGV + Nav2 + suru (drone'lar: batarya ve hedef UGV etiketli, inise ayrilan mor,
#   inen yesil; izleri, inis baslama cemberi, MATLAB inis plani, gorev durumu). Gorunumler:
#   Views panelinde 'Genel bakis', 'Lideri takip', 'UGV'yi takip'.
# Bellek: her MATLAB sunucusu ~2 GB; 3 sunucu + Gazebo (5 kamera) + Nav2 ~14 GB'a yakin.
# Gorev bitince her sey incelemek icin acik kalir (MATLAB inis grafikleri dahil); CTRL+C kapatir.
# Kayitlar: suru_kayit/gorev_<tarih_saat>/
# Not: baslat.sh ve suru_test.sh ile ayni anda calismaz.
# =====================================================================

# ------------------------- GOREV AYARLARI -------------------------
UGV_HEDEF="${UGV_HEDEF:-}"               # bos: RViz'den verilir | "x,y,yaw_derece" (map): otomatik
IRTIFA="${IRTIFA:-40}"                    # seyir irtifasi [m]: dunyadaki en yuksek agac 34.2 m, (100,-89)'da
SEKIL="${SEKIL:-V}"
ARALIK="${ARALIK:-5}"
GRAF="${GRAF:-wing}"
YAKLASMA_HIZI="${YAKLASMA_HIZI:-8.0}"     # liderin UGV'ye yaklasma hizi [m/s]
V_MAX="${V_MAX:-12}"                      # drone'larin hiz siniri [m/s]: takipcilere donuslerde pay (PX4 MPC_XY_VEL_MAX 12)
ALCALMA_MESAFESI="${ALCALMA_MESAFESI:-100}" # suru UGV'ye bu yatay mesafe kalinca 1. inis baslar [m]
ALCALMA_HIZI="${ALCALMA_HIZI:-1.5}"       # [m/s] (PX4 MPC_Z_VEL_MAX_DN 1.5); 40 -> 15 m: ~17 s
GOZLEM_IRTIFASI=15.0                      # UGV'nin ustunde; burada tag aranir (drone_mission hover_height)
GOZLEM_SAG=0                              # 0: dogrudan UGV'nin GPS konumunun ustu (tag kameranin ortasinda)
INIS_MODU="${1:-${INIS_MODU:-paralel}}"   # paralel: inisler ayni anda | serial: birlikte alcalir, sira sira iner
GOZLEM_ACIKLIGI="${GOZLEM_ACIKLIGI:-3.0}" # 15 m bekleme noktalari UGV'lerden disari bu kadar [m]
BATARYA="${BATARYA:-}"                    # bos: her drone'a rastgele %30-70 | "b1,b2,b3,b4,b5" (uav_1..uav_5)
TOHUM="${TOHUM:-}"                        # rastgele bataryalarin tohumu (bos: zamandan; ekrana yazilir)
GRAFIK="${GRAFIK:-1}"                     # 1: MATLAB inis grafikleri, butun drone'lar inince (pencere + asdf/data/landing_plot_*.png) | 0: yok
AYRILMA="${AYRILMA:-2.0}"                 # inis: drone'lar arasi ayrilma esigi (yatay ve dikey) [m]; demo icin buyutulebilir
OTOMATIK="${OTOMATIK:-0}"                 # 0: kalkis RViz 'Suru Gorev' panelinden ('Kalkis') | 1: hazir olunca kendiliginden
# Dogus (DOGUS): uzak (varsayilan) ya da yakin. yakin: UGV'den (0,0) ~100 m: guneybatidaki duz alan, (-88.9..-96.9, -52.5), 2'ser m
#   arayla; zemin 0.00 +- 0.04 m (baylands mesh'inden olculdu), 10 m icinde agac yok; UGV'ye 103-110 m.
#   Not: ALCALMA_MESAFESI 100 m oldugundan inisler UGV hareket edince hemen baslar.
# uzak: dunyanin izin verdigi en uzak duz yol: guneydogu yolunun ucu, UGV'ye 531-539 m (Gazebo arazisi x<=576 m'de
#   bitiyor). Yol merkez hattinda 2'ser m arayla, 8 m icinde engel yok.
# z = zemin + 0.3 m.
DOGUS="${DOGUS:-uzak}"
if [ "$DOGUS" = uzak ]; then
    LIDER_KONUMU="511.00,-144.72,0.03"
    TAKIPCI_KONUMLARI=("513.00,-144.70,0.05" "515.00,-144.70,0.08" "516.99,-144.50,0.11" "518.99,-144.48,0.15")
    ILK_YON="0,0,-511,145"
else
    LIDER_KONUMU="-88.90,-52.50,0.31"
    TAKIPCI_KONUMLARI=("-90.90,-52.50,0.27" "-92.90,-52.50,0.27" "-94.90,-52.50,0.27" "-96.90,-52.50,0.26")
    ILK_YON="0,0,89,52.5"
fi
# SENARYO=inis (inis_senaryosu.sh): yalnizca inecek 3 drone, 40 m'de hazir bekler; RViz 'Publish Point' ile
# secilen noktaya 40 m'de gider, 'Inisi baslat' ile UGV'lere yonelip iner. UGV'ler gorevdeki gibi.
SENARYO="${SENARYO:-gorev}"
if [ "$SENARYO" = inis ]; then
    TAKIPCI_KONUMLARI=("${TAKIPCI_KONUMLARI[@]:0:2}")
    IRTIFA="${HAZIR_IRTIFA:-40}"
fi
# Formasyonun ilk yonu (ILK_YON, yukarida): drone'lardan UGV'nin baslangicina (0,0) dogru (rota yalnizca yon icin)
RVIZ="${RVIZ:-1}"                         # 1: RViz acilsin (UGV'ye hedef buradan verilir)
UGV_ARKA="${UGV_ARKA:--2.0}"              # UGV takipcileri liderin govde frame'inde x [m] (eksi: arkasinda)
UGV_YAN="${UGV_YAN:-1.0}"                 # UGV takipcileri liderin +-UGV_YAN m solunda / saginda
# inise musait UGV'ler, inis sirasiyla: ns:tag:ileri:sol (lider UGV'nin govde frame'inde)
UGVS="a200_0000:0:0.0:0.0;a200_0001:1:$UGV_ARKA:$UGV_YAN;a200_0002:2:$UGV_ARKA:-$UGV_YAN"
# -----------------------------------------------------------------

WS="$HOME/ros2_swarm_drones_ws"
PX4_DIR="$HOME/PX4-Autopilot"
MATLAB_BIN=/usr/local/MATLAB/R2026a/bin/matlab
ASDF="${ASDF:-$WS/matlab}"                 # MATLAB inis planlayicisi (bu depoda; eski yer: ~/Downloads/asdf-master/asdf)
WORLD=baylands
N=$((1 + ${#TAKIPCI_KONUMLARI[@]}))
KAYIT="$WS/suru_kayit/gorev_$(date +%Y-%m-%d_%H-%M-%S)"
use_rviz=false
[ "$RVIZ" = 1 ] && use_rviz=true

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
    echo "[x] Acik bir simulasyon var (PX4 / Gazebo). Once onu kapatin."
    exit 1
fi
# onceki bir kosudan kapanmadan kalan surecler: Nav2 (or. iki planner_server) Nav2'yi bozar; eski
# drone_mission'lar devirde ayni drone'u yeni kosununkiyle birlikte surer
ESKI="__ns:=/a200_000|lib/move_drone/|ros_gz_bridge/parameter_bridge|clearpath_generator_common|apriltag_ros/apriltag_node|landing\.runServer"
if pgrep -f -- "$ESKI" >/dev/null; then
    echo "[x] Onceki bir kosudan kalan surecler acik:"
    pgrep -af -- "$ESKI" | cut -c1-110 | sed 's/^/      /'
    echo "    Kapatip tekrar calistirin:  pkill -f -- '$ESKI'"
    exit 1
fi
fastdds shm clean > /dev/null 2>&1 || true    # kapanmis sureclerin DDS paylasimli bellek dosyalari

# ---- batarya ve inis plani (suru_gorev.py ile ayni hesap) ----
case "$INIS_MODU" in
    paralel|serial) ;;
    *) echo "[x] inis modu '$INIS_MODU' gecersiz: paralel ya da serial (./gorev.sh serial)"; exit 1 ;;
esac
PLAN="$(python3 "$WS/suru_gorev.py" --sadece-plan --n $N --batarya="$BATARYA" --tohum="$TOHUM" --ugvs="$UGVS" \
    --mod=$INIS_MODU --gozlem-acikligi="$GOZLEM_ACIKLIGI")" \
    || { echo "[x] inis plani hesaplanamadi"; exit 1; }
BATARYA=$(awk '/^BATARYA/{print $2}' <<< "$PLAN")
TOHUM=$(awk '/^TOHUM/{print $2}' <<< "$PLAN")
INISLER=()                                # "drone batarya ugv tag ileri sol bekleme_ileri bekleme_sol"
while read -r _ k bat ns tag f l gf gl; do INISLER+=("$k $bat $ns $tag $f $l $gf $gl"); done < <(grep '^INIS ' <<< "$PLAN")
INENLER=$(for x in "${INISLER[@]}"; do echo "${x%% *}"; done | paste -sd,)

# ---- kapatma ----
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
    pkill -TERM -f "landing.runServer" 2>/dev/null
    dur "$RVIZ_PID" "suru_rviz" 2
    dur "$DEMO_PID" "demo_yonetici" 3                # yapay agaclari siler
    dur "$EGIM_PID" "egim_bekci" 2
    dur "$FORM_PID" "formation agent'lari" 5
    pkill -9 -f "lib/move_drone/formation_agent" 2>/dev/null
    for p in $MISSION_PIDS; do dur "$p" "drone_mission" 3; done
    pkill -f "lib/move_drone/drone_mission" 2>/dev/null       # ros2 run alt sureci kapanmayabiliyor
    dur "$KAMERA_PID" "kameralar" 5
    pkill -f "apriltag_ros/apriltag_node" 2>/dev/null
    pkill -f "lib/move_drone/gimbal_gazebo_node" 2>/dev/null
    for p in $UGV_AGENT_PIDS; do dur "$p" "ugv_formation_agent" 3; done
    pkill -f "lib/move_drone/ugv_formation_agent" 2>/dev/null
    for p in $LOC_PIDS; do dur "$p" "UGV lokalizasyonu" 5; done
    dur "$SISTEM_PID" "sistem.launch.py" 8
    dur "$SURU_PID" "takipci PX4'ler" 6
    dur "$PX4_PID" "uav_1 PX4" 5
    pkill -9 -x px4 2>/dev/null
    dur "$AGENT_PID" "MicroXRCEAgent" 3
    dur "$QGC_PID" "QGroundControl" 6
    pkill -f QGroundControl 2>/dev/null
    for p in $UGV_PIDS; do dur "$p" "Clearpath spawn" 5; done
    pkill -f -- "__ns:=/a200_000" 2>/dev/null                 # kapanmayan Nav2 / RViz / UGV node'lari
    dur "$GZ_PID" "Gazebo" 8
    pkill -TERM -f "^gz sim" 2>/dev/null
    sleep 1
    pkill -9 -f "^gz sim" 2>/dev/null
    pkill -9 -f "landing.runServer" 2>/dev/null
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
trap 'exit 129' HUP                       # pencere kapatilirsa da her sey kapansin (kapat)

mkdir -p "$KAYIT"
echo "=== ANA SENARYO: $N gimballi drone, ${#INISLER[@]} UGV'ye bataryaya gore inis ($INIS_MODU), UGV hedefi: ${UGV_HEDEF:-RViz uzerinden} ==="
echo "    bataryalar: $(i=0; for b in ${BATARYA//,/ }; do i=$((i + 1)); printf 'uav_%d %%%d  ' $i $b; done)(tohum $TOHUM)"
for x in "${INISLER[@]}"; do
    read -r k bat ns tag f l gf gl <<< "$x"
    echo "    inis ($INIS_MODU): uav_$k (%$bat) -> $ns (tag $tag), 15 m bekleme noktasi (ileri $gf, sol $gl)"
done
echo "    kayit klasoru: $KAYIT"
MEM=$(awk '/MemAvailable/{printf "%.0f", $2 / 1048576}' /proc/meminfo)
[ "$MEM" -lt 12 ] && echo "    [!] bos bellek ${MEM} GB: ${#INISLER[@]} MATLAB sunucusu (~2 GB) + Gazebo icin az olabilir"

# ---- 1) Gazebo + UGV ----
echo "[1/7] Gazebo ($WORLD) aciliyor..."
( cd "$PX4_DIR/Tools/simulation/gz" && exec python3 simulation-gazebo --world $WORLD ) > "$KAYIT/gazebo.log" 2>&1 &
GZ_PID=$!
for _ in $(seq 90); do
    gz service -l 2>/dev/null | grep -q "^/world/$WORLD/create$" && break
    kill -0 "$GZ_PID" 2>/dev/null || { echo "[x] Gazebo kapandi (log: $KAYIT/gazebo.log)"; exit 1; }
    sleep 1
done
gz service -l 2>/dev/null | grep -q "^/world/$WORLD/create$" || { echo "[x] Gazebo 90 s icinde acilmadi"; exit 1; }

echo "[2/7] UGV surusu spawn ediliyor: a200_0000 (0,0), a200_0001 ($UGV_ARKA,$UGV_YAN), a200_0002 ($UGV_ARKA,-$UGV_YAN)..."
# Takipcilerin launch dosyalari sistem Clearpath paketleriyle (ayrinti ugv_suru.sh'ta). Hepsi yaw 0:
# Gazebo IMU'su yonu aracin dogdugu yone gore veriyor.
for ns in a200_0001 a200_0002; do
    env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "source /opt/ros/jazzy/setup.bash && \
        ros2 run clearpath_generator_gz generate_launch -s $HOME/clearpath_$ns" > "$KAYIT/uretim_$ns.log" 2>&1 \
        || { echo "[x] $ns launch dosyalari uretilemedi (log: $KAYIT/uretim_$ns.log)"; exit 1; }
done
UGV_PIDS=""
for spec in "$HOME/clearpath/:0.0:0.0:0000" "$HOME/clearpath_a200_0001/:$UGV_ARKA:$UGV_YAN:0001" \
            "$HOME/clearpath_a200_0002/:$UGV_ARKA:-$UGV_YAN:0002"; do
    IFS=: read -r setup x y id <<< "$spec"
    ( source "$HOME/clearpath_ws/install/setup.bash" && exec ros2 launch clearpath_gz robot_spawn.launch.py \
        world:=$WORLD setup_path:=$setup x:=$x y:=$y yaw:=0.0 ) > "$KAYIT/ugv_spawn_$id.log" 2>&1 &
    UGV_PIDS="$UGV_PIDS $!"
    sleep 8
done

# ---- 2) PX4'ler ----
echo "[3/7] MicroXRCEAgent, QGC ve PX4'ler (dogus: $DOGUS, lider $LIDER_KONUMU)..."
MicroXRCEAgent udp4 -p 8888 > "$KAYIT/xrce_agent.log" 2>&1 &
AGENT_PID=$!
( cd "$HOME/Downloads" && exec ./QGroundControl-x86_64.AppImage ) > /dev/null 2>&1 &
QGC_PID=$!
( cd "$PX4_DIR" && PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=x500_gimbal PX4_GZ_WORLD=$WORLD PX4_GZ_STANDALONE=1 \
    PX4_UXRCE_DDS_NS=uav_1 PX4_GZ_MODEL_POSE="$LIDER_KONUMU,0,0,0" PX4_PARAM_EKF2_DECL_TYPE=0 PX4_PARAM_CBRK_SUPPLY_CHK=894281 PX4_PARAM_EKF2_GPS_CHECK=1567 \
    PX4_GZ_FOLLOW_OFFSET_X=-16 PX4_GZ_FOLLOW_OFFSET_Y=-16 PX4_GZ_FOLLOW_OFFSET_Z=14 \
    exec ./build/px4_sitl_default/bin/px4 -d ) > "$KAYIT/px4_uav_1.log" 2>&1 &
PX4_PID=$!
sleep 5
"$WS/suru_px4.sh" "${TAKIPCI_KONUMLARI[@]}" > "$KAYIT/px4_takipciler.log" 2>&1 &
SURU_PID=$!

# ---- 3) MATLAB inis sunuculari: inen her drone'a bir tane (kendi penceresinde; grafigi orada acilir) ----
if [ ! -x "$MATLAB_BIN" ] || [ ! -d "$ASDF" ]; then
    echo "[x] MATLAB ($MATLAB_BIN) ya da $ASDF yok; inis yapilamaz."
    exit 1
fi
# (sunucular Nav2 hazir olduktan sonra acilir: isinmalari acilista ~2 cekirdek yiyor, inise kadar gerekmezler)

# ---- 4) ROS tarafi: kopruler, kamera + AprilTag, UGV konumu ve Nav2 ----
echo "[5/7] sistem.launch.py (/clock, UGV EKF/navsat, Nav2), $N drone'un kamerasi (AprilTag: uav_${INENLER//,/, uav_})..."
ros2 launch move_drone sistem.launch.py use_rviz:=$use_rviz rviz_config:=gorev.rviz use_rqt:=false \
    use_drone:=false drone_camera:=false > "$KAYIT/sistem.log" 2>&1 &
SISTEM_PID=$!
LOC_PIDS=""
UGV_AGENT_PIDS=""
for ns in a200_0001 a200_0002; do
    ros2 launch move_drone ugv_localization.launch.py namespace:=$ns > "$KAYIT/ugv_lokalizasyon_$ns.log" 2>&1 &
    LOC_PIDS="$LOC_PIDS $!"
done
# Kademeli baslatma: UGV EKF'leri (saat + TF zinciri) ayaga kalkmadan kalabalik drone tarafi baslamasin.
# Cok surec ayni anda acilinca bir dugum ROS kesfinde /clock'u kacirabiliyor (or. odom EKF 'Waiting for
# clock' da kalir -> odom TF yok -> Nav2 kurulmaz); kalabalik baslamadan once hepsi dogrulanir.
echo "      UGV lokalizasyonu (lider: odometry/local + global, takipciler: odometry/global) ve Nav2 bekleniyor (en fazla 4 dk)..."
python3 -u "$WS/hazirlik_bekle.py" --sure 240 /a200_0000/odometry/local /a200_0000/odometry/global \
    /a200_0001/odometry/global /a200_0002/odometry/global 2>&1 | tee "$KAYIT/hazirlik.log"
if [ "${PIPESTATUS[0]}" != 0 ]; then
    echo "[!] Hazirlik tamamlanmadi (bir EKF ROS kesfinde saati kacirmis olabilir ya da Nav2 kurulamadi; sistem.log)."
    echo "    Devam ediliyor; UGV hareket etmezse CTRL+C ile kapatip ./gorev.sh'i yeniden baslatin."
fi
echo "[4/7] MATLAB inis sunuculari (${#INISLER[@]} sunucu tek MATLAB surecinde; hazir olmalari 1-3 dk)..."
# Tek surec: her MATLAB ~2 GB; 3 ayri surec 15 GB'lik makinede bellegi bitirip swap'a dusuruyordu
# (PX4 zaman asimlari, ROS kesfi kacirmalari, QGC cokmesi). Sunucularin adimlari sirayla calisir.
PLOT=false
[ "$GRAFIK" = 1 ] && PLOT=true
SPECS=""
for x in "${INISLER[@]}"; do
    read -r k bat ns tag f l gf gl <<< "$x"
    frame=landing_pad_link
    [ "$tag" != 0 ] && frame=landing_pad_link_$tag
    SPECS="$SPECS{'ns', '/landing/uav_$k', 'tf', '/uav_$k/tf', 'tagFrame', '$frame', 'name', 'uav_$k', 'ugvSpeedOdom', '/$ns/odometry/global', 'plot', $PLOT}, "
done
CMD="addpath(pwd); landing.runServer(Inf, 'servers', {${SPECS%, }})"
gnome-terminal --title="MATLAB inis sunuculari (uav_${INENLER//,/, uav_})" -- bash -c \
    "cd '$ASDF' && '$MATLAB_BIN' -batch \"$CMD\" 2>&1 | tee '$KAYIT/matlab.log'; exec bash"
ros2 launch move_drone suru_kamera.launch.py drones:="$(seq -s, 1 $N)" tag_drones:="$INENLER" \
    > "$KAYIT/kameralar.log" 2>&1 &
KAMERA_PID=$!
# baslangic formasyonunun tamami: ajanlar yer atamasini (auto_assign) bununla da yapabilir; calisirken
# RViz'deki 'UGV Formasyon' paneliyle degisir (/ugv_suru/formasyon). Carpisma onleyici ajanda hep acik.
FX=$(printf '%.2f' "$UGV_ARKA"); FY=$(printf '%.2f' "$UGV_YAN")
UGV_FORM=(-p "formation_names:=[a200_0001, a200_0002]" -p "formation_x:=[$FX, $FX]" -p "formation_y:=[$FY, -$FY]")
ros2 run move_drone ugv_formation_agent --ros-args -r __ns:=/a200_0001 -p offset_x:=$UGV_ARKA -p offset_y:=$UGV_YAN \
    -p "others:=[/a200_0000, /a200_0002]" "${UGV_FORM[@]}" > "$KAYIT/ugv_takipci_a200_0001.log" 2>&1 &
UGV_AGENT_PIDS="$UGV_AGENT_PIDS $!"
ros2 run move_drone ugv_formation_agent --ros-args -r __ns:=/a200_0002 -p offset_x:=$UGV_ARKA -p offset_y:=-$UGV_YAN \
    -p "others:=[/a200_0000, /a200_0001]" "${UGV_FORM[@]}" > "$KAYIT/ugv_takipci_a200_0002.log" 2>&1 &
UGV_AGENT_PIDS="$UGV_AGENT_PIDS $!"
sleep 4

# ---- 5) drone_mission (suru modu: devri bekler) + formasyon agent'lari ----
echo "[6/7] drone_mission'lar (suru modu, inen her drone'a bir tane) ve formation_agent'lar..."
# UGV egim bekcisi: UGV cok egimliyse (> 10 derece) /<ns>/inis_uygun false -> drone_mission inmez, 15 m'de bekler
ros2 run move_drone egim_bekci.py --ros-args -p use_sim_time:=true -p "ugvs:=[a200_0000, a200_0001, a200_0002]" \
    > "$KAYIT/egim_bekci.log" 2>&1 &
EGIM_PID=$!
MISSION_PIDS=""
for x in "${INISLER[@]}"; do
    read -r k bat ns tag f l gf gl <<< "$x"
    sag=$([[ $gl == -* ]] && echo "${gl#-}" || echo "-$gl")  # drone_mission: saga pozitif (iptalde bekleme noktasi)
    MINHIZ=-1.0                                        # UGV hareket etmese de tag gorulunce iner
    ros2 run move_drone drone_mission --ros-args -r __node:=drone_mission_uav_$k -p swarm_mode:=true \
        -p hover_height:=$GOZLEM_IRTIFASI -p px4_namespace:=/uav_$k -p target_system:=$k \
        -p landing_ns:=/landing/uav_$k -p tag_detection_topic:=/uav_$k/detections -p tag_id:=$tag -p small_tag_id:=$((tag + 100)) \
        -p hover_offset_forward:=$gf -p hover_offset_right:=$sag -p auto_landing_min_ugv_speed:=$MINHIZ \
        -p ugv_ok_topic:=/$ns/inis_uygun \
        -p target_ugv_fix_topic:=/$ns/sensors/gps_0/fix \
        -p drone_fix_topic:=/uav_$k/gps \
        -p "range_topics:=[/uav_$k/mesafe/asagi, /uav_$k/mesafe/ileri, /uav_$k/mesafe/yatay, /uav_$k/mesafe/yukari]" \
        -p "swarm_ids:=[$(seq -s, 1 $N)]" \
        -p "priority_order:=[$INENLER]" \
        -p separation_horizontal:=$AYRILMA -p separation_vertical:=$AYRILMA \
        > "$KAYIT/drone_mission_uav_$k.log" 2>&1 &
    MISSION_PIDS="$MISSION_PIDS $!"
done
ros2 launch move_drone formation.launch.py n:=$N leader:=1 graph:=$GRAF shape:=$SEKIL altitude:=$IRTIFA \
    spacing:=$ARALIK route:=$ILK_YON approach_speed:=$YAKLASMA_HIZI observe_height:=$GOZLEM_IRTIFASI \
    observe_offset_right:=$GOZLEM_SAG descend_distance:=$ALCALMA_MESAFESI descent_rate:=$ALCALMA_HIZI v_max:=$V_MAX \
    clock_bridge:=false > "$KAYIT/agentlar.log" 2>&1 &
FORM_PID=$!
# suru RViz katmani: TF'ler UGV'nin TF alanina (RViz a200_0000 namespace'inde)
python3 -u "$WS/suru_rviz.py" --n $N --leader 1 --graph "$GRAF" --descend-distance "$ALCALMA_MESAFESI" --observe-right "$GOZLEM_SAG" \
    --ugv a200_0000,a200_0001,a200_0002 --ugv-offsets="$UGV_ARKA:$UGV_YAN;$UGV_ARKA:-$UGV_YAN" \
    --ros-args -r /tf:=/a200_0000/tf > "$KAYIT/rviz.log" 2>&1 &
RVIZ_PID=$!
# demo senaryolari (RViz 'Demo Senaryolari' paneli): tek simulasyonda yeniden baslatmadan tetiklenir
python3 -u "$WS/demo_yonetici.py" --inenler "$INENLER" --n $N --world $WORLD --altitude "$IRTIFA" \
    > "$KAYIT/demo.log" 2>&1 &
DEMO_PID=$!

# ---- 6) gorev ----
MANUEL="--manuel"
[ "$OTOMATIK" = 1 ] && MANUEL=""
if [ -n "$MANUEL" ]; then
    echo "[7/7] Gorev durum makinesi: MATLAB sunuculari ve PX4'ler hazir olunca (1-3 dk) RViz 'Suru Gorev' panelinden"
    echo "      'Kalkis' ile baslatin (Dur / Devam / Inisi baslat / Eve don de oradan). UGV'ye 'Nav2 Goal' ile hedef verin."
else
    echo "[7/7] Gorev durum makinesi: MATLAB sunuculari ve PX4'ler hazir olunca (1-3 dk) drone'lar kalkip havada bekleyecek;"
    echo "      ne beklendigi asagida 15 s'de bir yazar. UGV'ye RViz'den 'Nav2 Goal' ile hedef verin."
fi
python3 -u "$WS/suru_gorev.py" --kayit "$KAYIT" --n $N --leader 1 --graph "$GRAF" --shape "$SEKIL" \
    --spacing "$ARALIK" --altitude "$IRTIFA" --observe-height "$GOZLEM_IRTIFASI" --ugv-hedef="$UGV_HEDEF" \
    --descend-distance "$ALCALMA_MESAFESI" \
    --batarya="$BATARYA" --tohum="$TOHUM" --ugvs="$UGVS" --mod=$INIS_MODU --gozlem-acikligi="$GOZLEM_ACIKLIGI" \
    --dogus="$(echo "$LIDER_KONUMU ${TAKIPCI_KONUMLARI[*]}" | sed -E 's/(-?[0-9.]+,-?[0-9.]+),-?[0-9.]+/\1/g')" \
    --senaryo "$SENARYO" $MANUEL 2>&1 | tee "$KAYIT/gorev.log"
SONUC=${PIPESTATUS[0]}

echo "------------------------------------------------------"
[ "$SONUC" = 0 ] && echo "GOREV TAMAM." || echo "GOREV BASARISIZ (ayrinti: $KAYIT/gorev.log)."
echo "Kayitlar: $KAYIT"
echo "Simulasyon incelemek icin acik (MATLAB inis grafikleri kendi pencerelerinde). Kapatmak icin CTRL+C."
echo "------------------------------------------------------"
while true; do sleep 3600 & wait $!; done     # wait: TERM/INT hemen islenir (arka planda calisirken de)
