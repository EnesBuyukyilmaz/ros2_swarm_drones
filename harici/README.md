# Calisma alaninin disinda degisen dosyalar (kopyalar)

Bu klasordeki dosyalar projenin parcasi ama baska dizinlerde kullaniliyor. Degistirince asil yerine kopyalayin.

| Bu klasorde | Asil yeri | Ne |
|---|---|---|
| `simulation-gazebo/models/x500_gimbal/model.sdf` | `~/.simulation-gazebo/models/x500_gimbal/model.sdf` | drone modeli: mesafe sensorleri (asagi, ileri, 360 yatay halka, yukari). Gazebo modelleri BURADAN yukler, `~/PX4-Autopilot/Tools/simulation/gz/models`'den degil |
| `simulation-gazebo/models/gimbal/model.sdf` | `~/.simulation-gazebo/models/gimbal/model.sdf` | gimbal kamerasi 30 Hz (inmeyen drone'larinki calisirken 15 Hz'e indirilir: suru_kamera.launch.py) |
| `apriltag_ros/AprilTagNode_hamming.patch` | `~/apriltag/src/apriltag_ros` (`git apply`) | hata duzeltme tablosu `max_hamming` kadar bit: tagCustom48h12'de dugum basina ~4.5 GB yerine ~70 MB |
| `landing_pad_description/meshes/*` | `~/clearpath_ws/src/landing_pad_description/meshes/` | ic ice tag dokulari (tagCustom48h12 buyuk ID 0/1/2 + ortada kucuk ID 100/101/102), uretici betik, pad DAE'leri |

MATLAB inis sunucusu bu depoda: `matlab/` (eski yeri `~/Downloads/asdf-master/asdf`; `ASDF=<yol>` ile degistirilebilir).
