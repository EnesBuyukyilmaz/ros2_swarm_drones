# Bir drone'un suruye paylastigi durum (formation_agent yayinlar).
# Formasyon icin sadece dinleyen komsular (lidere bir adim daha yakin olanlar),
# carpisma onleme icin yakindaki herkes kullanir.
# Butun vektorler ortak ENU frame'inde: Gazebo dunyasi (x dogu, y kuzey, z yukari).

uint8 MODE_IDLE = 0        # komut bekliyor (yerde)
uint8 MODE_HOVER = 1       # havada sabit bir noktada
uint8 MODE_FORMATION = 2   # formasyonda (lider: rotada ya da bekleme noktasinda)
uint8 MODE_LAND = 3        # iniyor
uint8 MODE_HOME = 4        # kalkis noktasinin ustune donuyor (inis oncesi)
uint8 MODE_RELEASED = 5    # PX4 baska node'a devredildi (inisi drone_mission yapiyor)
uint8 MODE_SOLO = 6        # inise ayrildi: formasyondan cikti, hedef UGV'nin ustune tek basina alcaliyor

std_msgs/Header header          # stamp: olcum ani (sim zamani), frame_id: "swarm_enu"
uint8 id                        # drone numarasi (uav_<id>)
uint8 mode
geometry_msgs/Vector3 p         # konum [m]
geometry_msgs/Vector3 v         # hiz [m/s]
geometry_msgs/Vector3 xi        # p - slot ofseti: formasyona gore konum [m]
geometry_msgs/Vector3 zeta      # v - ofsetin hizi [m/s]
geometry_msgs/Vector3 alpha     # liderin ivmesi (komsudan komsuya aktarilan ileri besleme) [m/s^2]
float64 psi                     # formasyonun yonu [rad], doguya gore saat yonu tersine
float64 dpsi                    # [rad/s]
float64 ddpsi                   # [rad/s^2]
bool armed                      # PX4 arm durumu
bool offboard                   # PX4 offboard modunda mi
bool preflight_ok               # PX4 on-ucus kontrolleri gecti (arm edilebilir)
float64 target_err              # hedefine uzaklik [m]: takipci slotuna, lider rotaya, HOME'da evine
uint8 leader_id                 # bu drone'a gore suru lideri (lider secimiyle degisir)
uint8[] parents                 # formasyon icin dinledigi komsular
uint8[] order                   # formasyon sirasi (ilk eleman lider); suruye yeniden katilan drone buradan ogrenir
