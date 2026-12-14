#!/bin/bash
# =====================================================================
# INIS SENARYOSU: inisi hizli gozlemlemek icin (gorev.sh SENARYO=inis).
#   - yalnizca inecek 3 drone (uav_1..uav_3); UGV'ler gorevdeki gibi formasyonda (Nav2)
#   - RViz 'Suru Gorev' paneli: 'Kalkis' -> drone'lar 40 m'ye cikip HAZIR bekler
#   - RViz 'Publish Point' araci ile haritada nokta secin -> drone'lar 40 m'de oraya gider
#     (yeni nokta secilebilir)
#   - noktaya varinca 'Inisi baslat' (daha once kapali) -> her drone kendi UGV'sine GPS ile yonelir, 100 m kala 15 m'ye alcalir, tag okununca
#     drone_mission'a devredilir ve MATLAB trajectory'leriyle iner (gorevdeki zincir)
#   - UGV'ye hedef: RViz 'Nav2 Goal' (ya da UGV_HEDEF="x,y,yaw" ile 'Inisi baslat'ta otomatik)
#   Dur / Devam / Eve don paneldeki gibi.
#
#   ./inis_senaryosu.sh
#   UGV_HEDEF="-101.9,-15.9,180" ./inis_senaryosu.sh
#   HAZIR_IRTIFA=30 ./inis_senaryosu.sh        # kalkis / hazir bekleme irtifasi (varsayilan 40 m)
# =====================================================================
cd "$(dirname "$0")" && SENARYO=inis exec ./gorev.sh "$@"
