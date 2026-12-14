# UGV surusunun formasyonu: takipcilerin lidere gore yerleri (slotlari).
# Ofsetler liderin govde frame'inde: x ileri (eksi: arkada), y sol (eksi: sag) [m].
# /ugv_suru/formasyon (kalici, transient_local): RViz'deki 'UGV Formasyon' paneli yayinlar.
# auto_assign true: yerler bir kume; takipciler kimin nereye gidecegini toplam yer degistirme (karesi)
# en az olacak sekilde kendileri secer (her ajan ayni hesap). false: names[i] -> (x[i], y[i]).
# Her takipci aldigi yeri <ns>/formasyon_slotu'na (PointStamped, kalici) yazar.

std_msgs/Header header
string leader              # lider UGV namespace'i (or. a200_0000)
string[] names             # takipci namespace'leri (or. a200_0001), x ve y ile ayni sirada
float64[] x                # ileri [m]
float64[] y                # sol [m]
bool auto_assign           # yerleri en kisa yola gore dagit
