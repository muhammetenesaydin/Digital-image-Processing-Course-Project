# MTCUGV — Otonom İnsansız Kara Aracı Yazılımı (UGVC-10)

Bu depo, **10. Askeri Teknik Kolej Uluslararası İnsansız Kara Aracı Yarışması (UGVC-10)** şartnamesi isterlerine tam uyumlu olarak geliştirilen modüler **ROS (Robot Operating System)** otonom sürüş, sensör füzyonu ve görev yönetim sistemidir.

Sistem, fiziksel test aracı üzerinde doğrudan test edilecek şekilde tasarlanmış olup; **ZED Stereo Kamera** ile şerit tespiti, **LiDAR** ile fiziksel engel tespiti ve bu iki kaynaktan beslenen **Katmanlı Maliyet Haritası (Layered Costmap)** ile güvenli otonom navigasyon sağlar.

---

## 📑 Dokümantasyon Rehberi

Tüm proje süreçleri, görev dağılımları ve test planları aşağıdaki dökümanlarda detaylandırılmıştır:

* 📋 **[WORKPLAN.md](WORKPLAN.md)**: Yarışma şartnamesi isterleri, puanlama kriterleri, teknik limitler ve 10 öncelikli modülün teknik detayları.
* 👥 **[TEAM_PLAN.md](TEAM_PLAN.md)**: 4 kişilik ekibin (K1–K4) veri akışı bazlı rol dağılımı, ROS Topic sözleşmeleri ve kabul kriterleri.
* ⚡ **[SPRINT_4_HAFTA.md](SPRINT_4_HAFTA.md)**: 1 aylık (4 haftalık) hızlandırılmış saha ve test takvimi, günlük/haftalık çalışma ritmi.

---

## 🏎️ Donanım Mimarisi

* **Otopilot / Kontrol Kartı:** Pixhawk (ArduRover / PX4) + MAVROS Köprüsü (USB `/dev/ttyACM0`)
* **Ön Görüş & Şerit Algılama:** ZED Stereo Kamera (RGB + Zemin Projeksiyonu)
* **Engel Algılama & Güvenlik:** 2D/3D LiDAR (`/scan` veya `/rear_scan` - USB `/dev/ttyUSB0`)
* **Konum & Yönelim:** GPS + Dahili Dual IMU (Pixhawk EKF)
* **Manuel Sürüş & E-Stop:** 2.4 GHz RF Kumanda + Donanımsal Mekanik E-Stop (Arka Ortada) + Donanımsal Kablosuz E-Stop (150 m)
* **Durum Göstergesi:** Güç açıkken **Sabit**, Otonom modda **Flaşör (Yanıp Sönen)** LED Işık
* **İşaretleme Cihazı:** WP2 hedef yüz tespitinde tetiklenen Lazer İşaretleyici

---

## 🧱 ROS Paket Yapısı (`src/`)

```text
auto/src/
├── mtc_ugv_msgs/          # Ortak ROS Mesaj, Servis ve Action tanımları
├── mtc_ugv_perception/    # ZED şerit tespiti & LiDAR engel algılama
│   ├── src/lane_detector_node.cpp       # ZED kamera HSV tabanlı şerit tespit ve zemin projeksiyonu
│   └── src/obstacle_detector_node.cpp   # LiDAR gövde filtreleme (self-filter) ve engel tespiti
├── mtc_ugv_navigation/    # Haritalama ve Otonom Seyrüsefer
│   ├── include/mtc_ugv_navigation/costmap.hpp # 2D Izgara Harita & Güvenlik Şişirmesi (Inflation)
│   ├── src/costmap_node.cpp             # Şerit ve LiDAR füzyonlu birleşik yerel maliyet haritası
│   └── src/waypoint_follower_node.cpp   # GPS Waypoint takipçisi (±1.5 m tolerans)
├── mtc_ugv_control/       # Pixhawk MAVROS köprüsü, hız sınırlayıcı (2-10 km/sa) ve PID
├── mtc_ugv_vision/        # WP2 hedef kişi yüz tanıma ve lazer tetikleyici (<35 sn)
├── mtc_ugv_mission/       # SMACH tabanlı 8 dakikalık tam yarışma Görev Yöneticisi
├── mtc_ugv_safety/        # E-Stop izleyici ve Durum Gösterge Işığı kontrolcüsü
├── mtc_ugv_teleop/        # 2.4 GHz RF kumanda ve telemetri aktarımı
├── mtc_ugv_bringup/       # Tüm sistem ve sensör başlatıcı (Launch) dosyaları
├── mtc_ugv_description/   # Robot URDF/TF tanımları
└── mtc_ugv_utils/         # Loglama ve test yardımcı araçları
```

---

## 🧭 Şerit ve Engel Haritalama Mimarisi (Perception & Costmap)

Aracın otonom olarak parkuru tamamlayabilmesi için iki temel algılama kaynağı birleştirilir:

1. **ZED Şerit Çizgileri (`/perception/lanes`):** 
   - Kameranın gördüğü yol zeminindeki beyaz ve sarı şerit pikselleri filtrelenir.
   - Pikseller robot koordinat sistemine (`base_link`) 3D nokta bulutu olarak izdüşürülür.
   - Harita üzerinde **"Sanal Duvar (Geçilemez Engel - Cost 100)"** olarak işaretlenir. Robot bu sınırın dışına çıkamaz.
2. **LiDAR Engelleri (`/perception/obstacles`):**
   - LiDAR taramasından aracın kendi gövdesi (Self-Filter) elenir.
   - Gerçek nesneler (dubalar, variller) haritaya **"Fiziksel Engel (Cost 100)"** olarak eklenir.
3. **Güvenlik Tamponu (Inflation - 45 cm):**
   - Engellerin ve şerit çizgilerinin çevresine robotun genişliği kadar tampon maliyet (`50`) eklenerek aracın sürtünmesi engellenir.
4. **Harita Çıktıları:**
   - `/costmap/local_grid` (`nav_msgs/OccupancyGrid`): $16m \times 16m$ (10 cm çözünürlük) 2D yerel ızgara harita.
   - `/costmap/markers` (`visualization_msgs/MarkerArray`): RViz için kırmızı engel küpleri ve sarı tampon küpleri.

---

## 🚀 Hızlı Başlangıç (Derleme ve Çalıştırma)

### 1. Derleme (Build)
```bash
cd ~/Desktop/UGV
./1_derle.sh
```

### 2. Çalıştırma
```bash
# Şerit Takip Modu (Varsayılan - Kamera + Hector SLAM + LiDAR):
./2_algo_baslat.sh
# veya: ./2_serit_takip.sh

# Waypoint Takip Modu (GPS/CSV):
./2_waypoint_takip.sh
```
```

### 2. Donanım ve Sensörleri Başlatma
```bash
# Pixhawk MAVROS bağlantısı
roslaunch mtc_ugv_bringup pixhawk.launch

# ZED Kamera ve LiDAR
roslaunch mtc_ugv_bringup sensors.launch
```

### 3. Şerit ve Engel Algılamayı Başlatma
```bash
# ZED kamera şerit algılama (/perception/lanes) ve LiDAR engel algılama (/perception/obstacles)
roslaunch mtc_ugv_perception perception.launch
```

### 4. Maliyet Haritası (Costmap) ve Navigasyonu Başlatma
```bash
# Ortak maliyet haritası (/costmap/local_grid) ve Waypoint takipçisi
roslaunch mtc_ugv_navigation navigation.launch
```

### 5. Yüz Tanıma ve Lazer Tetikleme Testi
```bash
# Yüz arama ve lazer işaretleme (<35 sn emniyet payı)
roslaunch mtc_ugv_vision face_detection.launch
```

### 6. Tüm Sistemi Tek Komutla Başlatma (Yarışma Koşusu)
```bash
roslaunch mtc_ugv_bringup robot.launch
```
