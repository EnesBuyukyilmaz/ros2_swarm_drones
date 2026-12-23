#!/bin/bash
# Suru icin ek PX4 SITL instance'lari: uav_2, uav_3, ... (uav_1'i baslat.sh acar).
#
# Onkosul: baslat.sh calisiyor (Gazebo baylands + uav_1 + MicroXRCEAgent 8888).
#
# Kullanim:
#   ./suru_px4.sh                     # uav_2..uav_5 yolun ustunde, uav_1 (0,-2)'den yol yonunde 2'ser m arayla
#   ./suru_px4.sh "0.9,-3.8" "1.8,-5.6"   # her arguman bir drone'un dogacagi x,y [m] (Gazebo ENU)
#   ./suru_px4.sh "112.65,-169.41,-0.32"  # x,y,z: zemin z=0.25'ten belirgin farkliysa (zemin + 0.3)
#   MODEL=x500 ./suru_px4.sh          # gimbalsiz model
#
# Her instance: lider gibi gimballi x500 (x500_gimbal_<i>), MAV_SYS_ID = i+1, ROS namespace uav_<i+1>.
# Yol (0,-2) civarinda kuzey-kuzeybatidan guney-guneydoguya uzanir; kenarlarinda kaldirim var.
# EKF2_DECL_TYPE=0: Gazebo manyetik alaniyla yon sapmasini azaltir (ayrinti baslat.sh'ta).
# Ciktilar: build/px4_sitl_default/rootfs/suru_<i>/out.log
# CTRL+C: bu betigin actigi PX4'lari kapatir ve modellerini dunyadan siler.

PX4_DIR="$HOME/PX4-Autopilot"
BUILD="$PX4_DIR/build/px4_sitl_default"
WORLD=baylands
MODEL="${MODEL:-x500_gimbal}"

POSES=("$@")
[ ${#POSES[@]} -eq 0 ] && POSES=("0.9,-3.8" "1.8,-5.6" "2.7,-7.4" "3.6,-9.2")

if ! gz service -l 2>/dev/null | grep -q "^/world/$WORLD/create$"; then
    echo "[x] Gazebo ($WORLD) calismiyor. Once baslat.sh."
    exit 1
fi

PIDS=()
NAMES=()
cleanup() {
    trap '' INT TERM
    echo -e "\n[!] Suru PX4'lari kapatiliyor..."
    for pid in "${PIDS[@]}"; do kill -TERM "$pid" 2>/dev/null; done
    sleep 2
    for pid in "${PIDS[@]}"; do kill -9 "$pid" 2>/dev/null; done
    for name in "${NAMES[@]}"; do
        gz service -s "/world/$WORLD/remove" --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean \
            --timeout 2000 --req "name: \"$name\" type: MODEL" >/dev/null 2>&1 \
            && echo "    -> $name dunyadan silindi"
    done
    exit 0
}
trap cleanup INT TERM

i=1
for pose in "${POSES[@]}"; do
    ns="uav_$((i + 1))"
    name="${MODEL}_$i"
    wd="$BUILD/rootfs/suru_$i"
    mkdir -p "$wd"
    rm -f "$wd"/parameters*.bson                      # her seferinde temiz parametreler
    case "$pose" in
        *,*,*) full="$pose,0,0,0" ;;                   # x,y,z verilmis
        *)     full="$pose,0.25,0,0,0" ;;              # x,y: baslangic bolgesi zemini ~ -0.1
    esac
    echo "[+] $ns: model $name, konum ($pose), MAV_SYS_ID $((i + 1))  (log: $wd/out.log)"
    (
        cd "$wd" || exit 1
        PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_$MODEL PX4_GZ_WORLD=$WORLD PX4_GZ_STANDALONE=1 \
        PX4_GZ_NO_FOLLOW=1 PX4_UXRCE_DDS_NS=$ns PX4_GZ_MODEL_POSE="$full" \
        PX4_PARAM_EKF2_DECL_TYPE=0 PX4_PARAM_CBRK_SUPPLY_CHK=894281 PX4_PARAM_EKF2_GPS_CHECK=1567 \
            exec "$BUILD/bin/px4" -i $i -d "$BUILD/etc" >out.log 2>&1
    ) &
    PIDS+=($!)
    NAMES+=("$name")
    sleep 4
    i=$((i + 1))
done

echo "------------------------------------------------------"
echo "${#PIDS[@]} ek PX4 calisiyor. Kontrol:  ros2 topic list | grep fmu/out/vehicle_local_position"
echo "Kapatmak icin bu terminalde CTRL+C."
echo "------------------------------------------------------"
wait
