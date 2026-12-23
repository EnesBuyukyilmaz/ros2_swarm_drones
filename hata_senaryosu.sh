#!/bin/bash
# =====================================================================
# HATA SENARYOSU (gorev.sh calisirken, ayri terminalde): egim beklemesi ve pad disina inis kurtarmasini
# tam gorevde bilerek tetikler. Gorev logunu (suru_kayit/gorev_*/gorev.log, en yenisi) izler:
#   1. EGIM  : ilk devirde ("drone_mission'a devrediliyor") egim_bekci esigi 0.5 dereceye iner -> butun
#              UGV'ler 'egimli' -> inen drone'lar 15 m'de EGIM_BEKLEME; EGIM_SURE (30 s) sonra esik 10
#              dereceye doner -> inisler kendiliginden devam etmeli
#   2. PAD DISI: ilk "INIS TAMAM"dan 5 s sonra o drone Gazebo'da UGV'sinin 3.5 m yanina, yere tasinir ->
#              UGV giderken drone_mission bunu (ham GPS) fark edip inisi geri almali, drone kalkip tag'i
#              bulup yeniden inmeli
#   ./hata_senaryosu.sh                 # gorev.sh'ten sonra: ikisi sirayla
#   ./hata_senaryosu.sh egim            # yalnizca egim beklemesi
#   ./hata_senaryosu.sh pad             # yalnizca pad disina inis kurtarmasi
# =====================================================================
WS="$HOME/ros2_swarm_drones_ws"
WORLD=baylands
EGIM_SURE="${EGIM_SURE:-30}"
SECIM="${1:-hepsi}"                     # egim | pad | hepsi
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"

log() { echo "[$(date +%T)] $*"; }
# ros2 param set yuk altinda servisi bulamayabiliyor: basarili olana kadar
ayarla() {
    for _ in $(seq 8); do
        timeout 20 ros2 param set /egim_bekci "$1" "$2" 2>&1 | grep -q successful && { log "egim_bekci $1 = $2"; return 0; }
    done
    log "[x] egim_bekci $1 = $2 ayarlanamadi"
    return 1
}

KAYIT=""
for _ in $(seq 120); do
    KAYIT=$(ls -td "$WS"/suru_kayit/gorev_* 2>/dev/null | head -1)
    [ -n "$KAYIT" ] && [ -f "$KAYIT/gorev.log" ] && break
    sleep 5
done
G="$KAYIT/gorev.log"
log "gorev logu: $G"

# 1) EGIM
if [ "$SECIM" != pad ]; then
until grep -q "drone_mission'a devrediliyor" "$G"; do sleep 1; done
log "ilk devir: egim esigi 0.5 dereceye indiriliyor (UGV'ler 'egimli' gorunecek)"
ayarla geri_esik 0.3
ayarla esik 0.5
sleep "$EGIM_SURE"
log "$EGIM_SURE s doldu: egim esigi 10 dereceye geri aliniyor"
ayarla geri_esik 7.0
ayarla esik 10.0
fi
[ "$SECIM" = egim ] && exit 0

# 2) PAD DISI
until grep -q "INIS TAMAM:" "$G"; do sleep 1; done
SATIR=$(grep -m1 "INIS TAMAM:" "$G")
K=$(echo "$SATIR" | sed -E 's/.*INIS TAMAM: uav_([0-9]+) (a200_[0-9]+).*/\1/')
UGV=$(echo "$SATIR" | sed -E 's/.*INIS TAMAM: uav_([0-9]+) (a200_[0-9]+).*/\2/')
log "ilk inis: uav_$K -> $UGV; 5 s sonra drone UGV'nin 3.5 m yanina (yere) tasinacak"
sleep 5
POZ=$(gz model -m "$UGV/robot" -p 2>/dev/null | grep -A1 "XYZ" | tail -1 | tr -d '[]')
read -r X Y Z ROLL PITCH YAW <<< "$(gz model -m "$UGV/robot" -p 2>/dev/null | grep -A2 "XYZ" | tail -2 | tr -d '[]' | tr '\n' ' ')"
if [ -z "$X" ] || [ -z "$YAW" ]; then
    log "[x] $UGV konumu okunamadi: '$POZ'"
    exit 1
fi
# UGV'nin sagina ya da soluna 3.5 m (yaw'a dik), zeminin 0.4 m ustu; 5 m icinde agac olmayan taraf
read -r NX NY <<< "$(python3 - <<PY
import math, numpy as np
t = np.load('$WS/suru_kayit/agac_noktalari.npy')
for d in (3.5, -3.5, 5.0, -5.0):
    x, y = $X + d * math.sin($YAW), $Y - d * math.cos($YAW)
    if not ((np.abs(t[:, 0] - x) < 5) & (np.abs(t[:, 1] - y) < 5)).any():
        print(f'{x:.2f} {y:.2f}'); break
else:
    print(f'{$X + 3.5 * math.sin($YAW):.2f} {$Y - 3.5 * math.cos($YAW):.2f}')
PY
)"
NZ=$(python3 -c "print(f'{$Z + 0.4:.2f}')")
MODEL="x500_gimbal_$((K - 1))"
log "$MODEL: ($X, $Y) UGV'den ($NX, $NY, $NZ)'ye tasiniyor"
gz service -s /world/$WORLD/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 5000 \
    --req "name: \"$MODEL\", position: {x: $NX, y: $NY, z: $NZ}, orientation: {w: 1}"
log "tasindi; beklenen: 'uav_$K INIS GERI ALINDI' ve yeniden inis"
until grep -q "uav_$K INIS GERI ALINDI" "$G"; do sleep 1; done
log "GERI ALINDI goruldu: $(grep -m1 "uav_$K INIS GERI ALINDI" "$G")"
until [ "$(grep -c "INIS TAMAM: uav_$K " "$G")" -ge 2 ] || grep -q "uav_$K INIS BASARISIZ" "$G"; do sleep 2; done
log "sonuc: $(grep "INIS TAMAM: uav_$K \|uav_$K INIS BASARISIZ" "$G" | tail -1)"
