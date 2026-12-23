#!/bin/bash
# =====================================================================
# DEMO SENARYOLARI: projedeki korunma / kurtarma ozelliklerini tek tek (video icin) gosterir.
#
#   ./demo_senaryolari.sh 0        # ONERILEN: tek simulasyon; senaryolar RViz 'Demo Senaryolari' panelinden
#                                  #   (demo_yonetici.py), yeniden baslatmadan, istenen sirayla
#   ./demo_senaryolari.sh          # menu
#   ./demo_senaryolari.sh 4        # dogrudan 4. senaryo
#
#   0  Tek simulasyon + RViz 'Demo Senaryolari' paneli (asagidakilerin hepsi, agaclar dahil)
#   1  Suru ici carpisma onleme (formasyon degisimleri, CBF)          gorev
#   2  Inis sirasinda drone'lar arasi ayrilma (yol verme)             gorev, AYRILMA=6 m (gorunsun diye)
#   3  Seyir katmanindan guvenli ayrilma (once dikey 4 m)              gorev
#   4  Asagida agac: alcalma 3 m'de durur, irtifa korunur              engel_testi.sh (tek drone + agac)
#   5  Onde agac: engel kacisi (dur, yuksel, UGV'yi uzaktan izle)      engel_testi.sh
#   6  Egimli landing pad: inis bekletilir                             gorev + hata_senaryosu.sh egim
#   7  Pad disina inis kurtarmasi: drone fark edip yeniden iner        gorev + hata_senaryosu.sh pad
#   8  Tag kaybi ve yeniden deneme                                     gorev + inen drone'un AprilTag'i 6 s durur
#   9  Hepsi tek gorevde (1, 2, 3, 6, 7, 8)
#
# 'gorev' senaryolari gorev.sh'i ayri bir pencerede acar (DOGUS=yakin: drone'lar UGV'ye ~100 m, OTOMATIK=1:
# hazir olunca kendiliginden kalkar, bataryalar sabit: uav_1 (lider), uav_3, uav_5 iner). UGV'ye hedefi RViz'den
# 'Nav2 Goal' ile verin (ya da UGV_HEDEF="x,y,yaw" ./demo_senaryolari.sh N). Senaryo bitince gorev penceresinde
# CTRL+C ile kapatin; bir sonraki senaryo yeni bir simulasyonla baslar.
# Ortam degiskenleri gorev.sh'e gecer (or. DOGUS=uzak ./demo_senaryolari.sh 3).
# Bu terminalde CTRL+C: demo durur VE actigi simulasyon (gorev.sh) kapanir. Senaryo kendiliginden bitince
# simulasyon kayit icin acik kalir; gorev penceresinde CTRL+C ile kapatilir.
# =====================================================================
WS="$HOME/ros2_swarm_drones_ws"
cd "$WS" || exit 1
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"

R=$'\e[1;31m'; Y=$'\e[1;33m'; G=$'\e[1;32m'; C=$'\e[1;36m'; N=$'\e[0m'
log()    { echo "${C}[$(date +%T)]${N} $*"; }
baslik() { echo; echo "${G}=== $* ===${N}"; }
izle()   { echo "${Y}  IZLE:${N} $*"; }

simulasyon_acik() { pgrep -x px4 >/dev/null || pgrep -f "^gz sim" >/dev/null; }

# ---- CTRL+C: demo + actigi gorev.sh kapanir -------------------------------------------
GOREV_PID=""; CANLI_PID=""; HATA_PID=""
durdur() {
    trap '' INT TERM
    echo
    log "${R}CTRL+C${N}: demo durduruluyor"
    kill $CANLI_PID $HATA_PID 2>/dev/null
    pkill -P $$ 2>/dev/null                              # tail / grep / ros2 topic pub
    if [ -n "$GOREV_PID" ] && kill -0 "$GOREV_PID" 2>/dev/null; then
        log "simulasyon kapatiliyor (gorev.sh pid $GOREV_PID; 1-2 dk surebilir)..."
        # gorev penceresinde CTRL+C'nin aynisi: on plandaki suru_gorev.py | tee ile birlikte butun gruba SIGINT
        # (yalnizca gorev.sh'e gonderilse bash, on plandaki komut bitene kadar trap'i calistirmaz)
        local pg; pg=$(ps -o pgid= -p "$GOREV_PID" | tr -d ' ')
        if [ -n "$pg" ] && [ "$pg" != "$(ps -o pgid= -p $$ | tr -d ' ')" ]; then
            kill -INT -- "-$pg"
        else
            kill -INT "$GOREV_PID"
        fi
        for _ in $(seq 180); do kill -0 "$GOREV_PID" 2>/dev/null || break; sleep 1; done
        kill -0 "$GOREV_PID" 2>/dev/null && { log "gorev.sh kapanmadi, zorla"; kill -TERM "$GOREV_PID"; }
    fi
    simulasyon_acik && log "${Y}uyari${N}: hala acik PX4 / Gazebo var" || log "simulasyon kapandi"
    exit 130
}
trap durdur INT TERM

# ---- gorev.sh'i ayri pencerede ac, yeni kayit klasorunu bekle -------------------------
G_LOG=""; KAYIT=""
gorev_baslat() {
    if simulasyon_acik; then
        echo "${R}[x] Acik bir simulasyon var. Once onun penceresinde CTRL+C ile kapatin.${N}"
        exit 1
    fi
    local once; once=$(ls -td "$WS"/suru_kayit/gorev_* 2>/dev/null | head -1)
    local ortam="DOGUS=${DOGUS:-yakin} OTOMATIK=1 GRAFIK=${GRAFIK:-0} BATARYA=${BATARYA:-35,60,40,70,45} AYRILMA=${AYRILMA:-2.0}"
    [ -n "${UGV_HEDEF:-}" ] && ortam="$ortam UGV_HEDEF=$UGV_HEDEF"
    log "gorev.sh ayri pencerede aciliyor ($ortam)"
    gnome-terminal --title="DEMO gorev.sh" -- bash -c "cd '$WS' && env $ortam ./gorev.sh; exec bash"
    log "kayit klasoru bekleniyor..."
    for _ in $(seq 30); do                                # pencerede calisan gorev.sh (CTRL+C'de kapatmak icin)
        GOREV_PID=$(pgrep -n -f "bash \./gorev\.sh$")
        [ -n "$GOREV_PID" ] && break; sleep 1
    done
    [ -z "$GOREV_PID" ] && log "${Y}uyari${N}: gorev.sh sureci bulunamadi; CTRL+C simulasyonu kapatamaz"
    for _ in $(seq 120); do
        KAYIT=$(ls -td "$WS"/suru_kayit/gorev_* 2>/dev/null | head -1)
        [ -n "$KAYIT" ] && [ "$KAYIT" != "$once" ] && [ -f "$KAYIT/gorev.log" ] && break
        KAYIT=""; sleep 5
    done
    [ -z "$KAYIT" ] && { echo "${R}[x] gorev.sh kayit klasoru olusmadi${N}"; exit 1; }
    G_LOG="$KAYIT/gorev.log"
    log "gorev logu: $G_LOG"
    [ -z "${UGV_HEDEF:-}" ] && izle "drone'lar formasyona oturunca RViz'den lider UGV'ye 'Nav2 Goal' verin (yoksa inisler baslamaz)"
}

# log'da desen gorunene kadar bekle (gorev logu kapanirsa cik)
bekle() {
    local desen="$1" not="$2"
    [ -n "$not" ] && log "bekleniyor: $not"
    until grep -q -- "$desen" "$G_LOG" 2>/dev/null; do
        simulasyon_acik || { echo "${R}[x] simulasyon kapandi${N}"; exit 1; }
        sleep 1
    done
}

komut() { timeout 15 ros2 topic pub --once /suru_gorev/komut std_msgs/msg/String "{data: '$1'}" >/dev/null 2>&1; log "komut: $1"; }

# gorev logunu (ve istenirse drone_mission loglarini) desene gore canli goster
canli() {   # canli <desen> [dosyalar...]
    local desen="$1"; shift
    tail -n0 -F "${@:-$G_LOG}" 2>/dev/null | grep --line-buffered -E "$desen" &
    CANLI_PID=$!
}

# ---- senaryolar -----------------------------------------------------------------------
s1_carpisma() {
    baslik "1. Suru ici carpisma onleme (formasyon degisimleri)"
    izle "drone'lar yeni sekle gecerken yollari kesisir; birbirine 2.5 m'den fazla yaklasmadan yavaslayip yol verirler"
    izle "RViz'de yakin plan; Suru Gorev panelinde suru tablosunda slot hatalari"
    bekle "formasyon oturdu" "suru kalkip V formasyonuna otursun"
    for s in line column circle v; do
        komut "sekil $s"
        log "sekil $s: ~30 s izleyin"
        sleep 30
    done
    log "formasyon degisimleri bitti"
}

s2_ayrilma() {
    baslik "2. Inis sirasinda drone'lar arasi ayrilma"
    izle "paralel inislerde onceligi dusuk drone, komsusu ${AYRILMA:-6} m'den yakinsa yerinde durur / alcalmayi keser"
    izle "Suru Gorev paneli 'Engel' sutunu: 'uav_X ile carpisma onleniyor: yol veriyor'"
    izle "(gercek esik 2 m; demoda gorunsun diye ${AYRILMA:-6} m)"
    bekle "INISLER BASLIYOR" "inisler baslasin"
    canli "AYRILMA" "$KAYIT"/drone_mission_uav_*.log
    bekle "butun inisler tamam" "inisler bitsin"
    kill "$CANLI_PID" 2>/dev/null
}

s3_katman() {
    baslik "3. Seyir katmanindan guvenli ayrilma"
    izle "inise ayrilan drone suru katmanindan once DIKEY ~4 m iner, sonra yatay gider: diger drone'larin arasindan gecmez"
    izle "Gazebo'da yandan gorunum en iyisi; RViz'de inise ayrilan drone mor"
    bekle "INISLER BASLIYOR" "inisler baslasin"
    canli "alcaliyor|INISLER|devrediliyor"
    bekle "drone_mission'a devrediliyor" "ilk devir"
    sleep 20
    kill "$CANLI_PID" 2>/dev/null
}

s4_agac_alt() {
    baslik "4. Asagida agac: alcalma 3 m'de durur, irtifa korunur"
    izle "drone hedefe (agacin icinde) alcalmak ister; agaca dikeyde 3 m kalinca durur, kanopiye girmez"
    izle "terminalde 'sensor asagi' mesafesi; drone_mission logunda ENGEL satirlari"
    simulasyon_acik && { echo "${R}[x] Acik bir simulasyon var; once kapatin.${N}"; exit 1; }
    GUI=1 ASAMA=alcalma ./engel_testi.sh
}

s5_agac_on() {
    baslik "5. Onde agac: engel kacisi"
    izle "drone 15 m'de agacin icinden gecen rotada: yatay halka agaci gorunce durur, yukselir, agacin ustunden"
    izle "gecer, UGV'nin ustunde yeniden 15 m'ye iner (kacarken UGV'yi engele dogru gitmeden izler)"
    simulasyon_acik && { echo "${R}[x] Acik bir simulasyon var; once kapatin.${N}"; exit 1; }
    GUI=1 ASAMA=gecis ./engel_testi.sh
}

s6_egim() {
    baslik "6. Egimli landing pad"
    izle "ilk devirde egim esigi gecici olarak 0.5 dereceye iner: butun UGV'ler 'egimli' gorunur"
    izle "inen drone'lar 15 m'de EGIM_BEKLEME; panelde 'landing pad egimli' ve kirmizi UGV satiri"
    izle "${EGIM_SURE:-30} s sonra esik 10 dereceye doner: inisler kendiliginden devam eder"
    "$WS/hata_senaryosu.sh" egim
}

s7_pad() {
    baslik "7. Pad disina inis kurtarmasi"
    izle "ilk inen drone 5 s sonra UGV'nin 3.5 m yanina (yere) tasinir; drone_mission ham GPS'ten fark eder"
    izle "beklenen: 'INIS GERI ALINDI', drone kalkar, tag'i bulur ve yeniden iner"
    "$WS/hata_senaryosu.sh" pad
}

s8_tag() {
    baslik "8. Tag kaybi ve yeniden deneme"
    izle "inen drone INIS_TAKIP'te iken AprilTag'i 6 s durdurulur (kamera tag'i 'gormez')"
    izle "beklenen: 'TEKRAR n/sinirsiz: hedef tag 3 s gorulmuyor' -> 15 m'ye cikar, tag'i gorunce yeniden iner"
    bekle "drone_mission: INIS_TAKIP" "bir drone MATLAB yorungesiyle inmeye baslasin (INIS_TAKIP)"
    local K; K=$(grep -m1 "drone_mission: INIS_TAKIP" "$G_LOG" | sed -E 's/.*uav_([0-9]+) drone_mission.*/\1/')
    local P=""
    for p in $(pgrep -f apriltag_node); do
        tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null | grep -qE "__ns:=/uav_${K}( |$)" && P="$p"
    done
    if [ -z "$P" ]; then
        echo "${R}[x] uav_$K'nin AprilTag sureci bulunamadi${N}"
        return 1
    fi
    log "uav_$K: AprilTag (pid $P) 6 s durduruluyor"
    kill -STOP "$P"; sleep 6; kill -CONT "$P"
    log "uav_$K: AprilTag yeniden calisiyor"
    canli "TEKRAR|INIS\]|TAG ARAMA|INDI" "$KAYIT/drone_mission_uav_$K.log"
    until grep -q "INIS TAMAM: uav_$K " "$G_LOG"; do simulasyon_acik || break; sleep 2; done
    kill "$CANLI_PID" 2>/dev/null
    log "uav_$K indi: $(grep -m1 "INIS TAMAM: uav_$K " "$G_LOG")"
}

s9_hepsi() {
    baslik "9. Hepsi tek gorevde: 1, 2, 3, 6, 7, 8"
    s1_carpisma
    izle "simdi RViz'den lider UGV'ye 'Nav2 Goal' verin (verilmediyse)"
    s3_katman
    "$WS/hata_senaryosu.sh" hepsi > "$KAYIT/demo_hata.log" 2>&1 &
    HATA_PID=$!
    log "egim (ilk devirde) ve pad disi (ilk iniste) hata_senaryosu.sh ile arka planda: $KAYIT/demo_hata.log"
    canli "AYRILMA" "$KAYIT"/drone_mission_uav_*.log
    local AYR_PID=$CANLI_PID
    s8_tag
    kill "$AYR_PID" 2>/dev/null
    bekle "butun inisler tamam" "inisler bitsin"
}

menu() {
    sed -n '10,19p' "$0" | sed 's/^#//'
    read -rp "Senaryo (0-9): " SECIM
}

SECIM="${1:-}"
[ -z "$SECIM" ] && menu
case "$SECIM" in
    0) gorev_baslat
       baslik "Tek simulasyon: senaryolari RViz 'Demo Senaryolari' panelinden secin"
       izle "drone'lar kalkip formasyona oturunca: '1. Suru ici carpisma' hemen; UGV'ye 'Nav2 Goal' verin"
       izle "ilk inisler UGV'ye hedef verilince kendiliginden baslar: inis senaryolarini (2-8) hedeften ONCE kurun"
       izle "inisler bitince 'Kalk ve katil', sonra yeni senaryolari kurup yeniden 'Inisleri baslat'"
       log "bu terminalde CTRL+C simulasyonu kapatir; demo logu: $KAYIT/demo.log"
       while simulasyon_acik; do sleep 5; done ;;
    1) gorev_baslat; s1_carpisma ;;
    2) AYRILMA="${AYRILMA:-6}"; gorev_baslat; s2_ayrilma ;;
    3) gorev_baslat; s3_katman ;;
    4) s4_agac_alt ;;
    5) s5_agac_on ;;
    6) gorev_baslat; s6_egim ;;
    7) gorev_baslat; s7_pad ;;
    8) gorev_baslat; s8_tag ;;
    9) AYRILMA="${AYRILMA:-6}"; gorev_baslat; s9_hepsi ;;
    *) echo "gecersiz secim: $SECIM"; exit 1 ;;
esac
baslik "senaryo bitti"
[ -n "$KAYIT" ] && echo "kayit: $KAYIT | gorev penceresinde CTRL+C ile kapatin"
