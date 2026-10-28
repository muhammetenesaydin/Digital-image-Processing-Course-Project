# 🚀 MTC-UGV: Otonom İnsansız Kara Aracı (UGVC-10)

Bu depo, **10. Askeri Teknik Kolej Uluslararası İnsansız Kara Aracı Yarışması (UGVC-10)** için geliştirilen otonom sürüş mimarisi, sensör füzyonu, görev kontrol sistemleri ve simülasyon ortamlarını içeren ana proje deposudur.

---

## 📌 Proje Özeti ve Yetenekler

MTC-UGV yazılım mimarisi, fiziksel araç üzerinde gerçek zamanlı ve güvenli otonom seyrüsefer gerçekleştirebilecek şekilde tasarlanmıştır:

* **📷 ZED Kamera ile Şerit Algılama:** Yol üzerindeki beyaz ve sarı şerit çizgilerini HSV uzayında filtreler ve robot gövdesine (`base_link`) göre 3D nokta bulutu olarak zemin düzlemine izdüşürür.
* **📡 LiDAR ile Engel Tespiti:** Aracın kendi gövdesini (self-filter) filtreleyerek gerçek engelleri (dubalar, variller, bariyerler) tespit eder.
* **🗺️ Katmanlı Maliyet Haritası (Layered Costmap):** Şeritleri "Sanal Duvar (Geçilemez Sınır)", LiDAR verilerini ise "Fiziksel Engel" olarak birleştirir. Engellerin etrafına $45\text{ cm}$'lik güvenlik tamponu (Inflation) ekleyerek aracın sürtünmesini engeller.
* **🎯 GPS & Waypoint Takibi:** Hedef koordinatlara $\pm 1.5\text{ m}$ hassasiyetle ulaşan otonom rota ve yönelim kontrolü.
* **🛑 E-Stop ve Güvenlik İzleyici:** Donanımsal mekanik ve kablosuz acil stop butonları ile sistem durumunu izleyen güvenlik katmanı.
* **🎯 Yüz Tanıma & Lazer İşaretleyici:** Görev noktasında (WP2) hedef şahsı tespit ederek lazer işaretleyiciyi otomatik tetikleyen bilgisayarlı görü modülü.

---

## 📂 Dizin Yapısı

```text
UGV/
├── auto/                    # 🚗 ANA OTONOMİ MİMARİSİ (ROS 1 Noetic)
│   ├── src/
│   │   ├── mtc_ugv_bringup/       # Tüm sistem launch dosyaları
│   │   ├── mtc_ugv_control/       # Pixhawk MAVROS köprüsü ve motor kontrolü
│   │   ├── mtc_ugv_description/   # Robot URDF ve TF dönüşümleri
│   │   ├── mtc_ugv_mission/       # SMACH tabanlı yarışma görev yöneticisi
│   │   ├── mtc_ugv_description/   # Robot URDF, TF ve Gazebo pist dünyaları (worlds/)
│   │   ├── mtc_ugv_mission/       # SMACH tabanlı yarışma görev yöneticisi
│   │   ├── mtc_ugv_msgs/          # Özel ROS mesaj ve servis tanımları
│   │   ├── mtc_ugv_navigation/    # Costmap (Haritalama) ve Waypoint takipçisi
│   │   ├── mtc_ugv_perception/    # ZED şerit tespiti ve LiDAR engel algılama
│   │   ├── mtc_ugv_safety/        # E-Stop izleyici ve durum LED flaşörü
│   │   ├── mtc_ugv_teleop/        # RF kumanda ve telemetri aktarımı
│   │   ├── mtc_ugv_utils/         # Yardımcı araçlar ve test araçları
│   │   └── mtc_ugv_vision/        # Hedef yüz tanıma ve lazer tetikleyici
│   ├── README.md                  # auto paketinin detaylı teknik dokümantasyonu
│   ├── WORKPLAN.md                # Yarışma şartnamesi isterleri ve iş planı
│   ├── TEAM_PLAN.md               # Ekip rol dağılımı ve veri akış sözleşmeleri
│   └── SPRINT_4_HAFTA.md          # 4 haftalık saha test takvimi
│
├── rover-sim-main/          # 💻 DOCKER & GAZEBO SİMÜLASYONU
│   ├── rover_sim/
│   │   ├── worlds/                # Gazebo pist modelleri (aracparkur1.sdf, autorace)
│   │   ├── config/                # Waypoint rotaları (aracparkur1_waypoints.csv)
│   │   └── launch/                # SITL ve Gazebo başlatıcıları
│   ├── docker-compose.yml         # GPU destekli Docker simülasyon ortamı
│   └── Dockerfile                 # ArduPilot SITL + Gazebo imaj tanımı
│
└── .gitignore               # Git için optimize edilmiş filtreleme kuralları
```

---

## 🛠️ Kurulum ve Derleme (Build)

### Gereksinimler
* Ubuntu 20.04 (ROS Noetic) veya Docker ortamı
* OpenCV 4.x
* PCL (Point Cloud Library)
* MAVROS & ArduPilot

### Adım Adım Kurulum

```bash
# 1. Depoyu klonlayın
git clone <repo-url>
cd UGV

# 2. Çalışma alanını derleyin
cd auto
catkin_make
source devel/setup.bash
```

---

## ⚡ Hızlı Başlangıç

### Sensörleri ve Algılama Katmanını Başlatma:
```bash
# Şerit tespiti (ZED) ve Engel algılama (LiDAR)
roslaunch mtc_ugv_perception perception.launch
```

### Harita ve Navigasyonu Başlatma:
```bash
# Birleşik Costmap ve Waypoint takipçisi
roslaunch mtc_ugv_navigation navigation.launch
```

### Tüm Sistemi Tek Komutla Başlatma:
```bash
# Sensörler, kontrol, güvenlik, algılama, harita ve görev yöneticisi
roslaunch mtc_ugv_bringup robot.launch
```

---

## 📡 Temel ROS Konuları (Topics)

| Konu (Topic) | Mesaj Tipi | Açıklama |
| :--- | :--- | :--- |
| `/perception/lanes` | `sensor_msgs/PointCloud2` | ZED kameradan çıkarılan 3D şerit sınırları |
| `/perception/obstacles` | `sensor_msgs/PointCloud2` | LiDAR'dan filtrelenmiş 3D fiziksel engeller |
| `/costmap/local_grid` | `nav_msgs/OccupancyGrid` | Şerit ve engellerin birleştiği 2D yerel maliyet haritası |
| `/costmap/markers` | `visualization_msgs/MarkerArray` | RViz 3D engel (kırmızı) ve tampon (sarı) küpleri |
| `/cmd_vel/auto` | `geometry_msgs/Twist` | Otonom sürüş hız ve açı komutları |
| `/mission/goal` | `mtc_ugv_msgs/MissionGoal` | Görev yöneticisi hedef waypoint bildirimi |

---

## 📄 Lisans
Bu proje [MIT Lisansı](LICENSE) kapsamında lisanslanmıştır.

# UGV
# UGV
