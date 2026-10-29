# 🚀 UGV: Otonom Sürüş, Şerit Takibi, Hector SLAM ve Simülasyon Platformu

Bu depo, insansız kara aracının (UGV) **Gazebo Harmonic + ArduPilot SITL** simülasyon ortamında gerçek zamanlı **Kamera Tabanlı Şerit Takibi, Hector SLAM Haritalama (`/map`), LiDAR Engelden Kaçma ve Otonom Seyrüsefer** yapabilmesi için geliştirilmiş entegre çalışma alanıdır.

Tüm algoritmalar ve başlatma betikleri doğrudan **MTC UGV (`mtc_ugv_*`)** paket mimarisi içine gömülüdür. Çalışma alanında hiçbir harici/dağınık betik bulunmaz.

---

## 📌 Mimari ve Sürüş Modları

Sistem Docker konteyneri (`rover_sim`) ve ana makine arasındaki köprü üzerinden çalışır:

1. **`sim/` (Simülasyon Katmanı):**
   * **Gazebo Harmonic:** Aracın fiziksel dünyası, 6 tekerlek dinamiği, ZED kamera (`/camera/image_raw`) ve 2D LiDAR (`/scan`) sensör simülasyonu.
   * **ArduPilot SITL:** Aracın otopilot beyni (Skid-steer Rover).
   * **MAVProxy:** SITL ile entegre canlı konsol ve 2D harita paneli.
   * **Yarışma Parkuru:** `aracparkur1.sdf` pisti.

2. **`algo/` (MTC UGV Otonom Paket Mimarisi - ROS 2 Humble / C++):**
   * **`mtc_ugv_perception` (Şerit Takip Modu - Varsayılan):**
     * `src/lane_follower_node.cpp`: Kamera (`/camera/image_raw`) görüntüsünden beyaz ve sarı pist şeritlerini HSV uzayında filtreler.
     * Yol merkez çizgisini ve sapma açısını hesaplar. Waypoint gerektirmez.
     * LiDAR (`/scan`) ile yol üzerindeki duba ve engelleri tespit eder, etrafından kavis çizer.
     * Engele aşırı yakın ($< 1.15\text{ m}$) durumlarda otomatik **Geri Vitesle Kurtarma (Reverse Recovery)** uygular.
     * Kalıcı **Hector SLAM** ızgara haritasını (`/map`) oluşturur.
     * Ayıklanan şeritleri ve hedef merkezini `/perception/lane_debug` üzerinde canlı yayınlar.
   * **`mtc_ugv_navigation` (Waypoint Modu & SLAM / Costmap):**
     * `src/waypoint_follower_node.cpp`: `config/aracparkur1_waypoints.csv` dosyasındaki koordinatları sırayla takip eder.
     * `include/mtc_ugv_navigation/slam_map.hpp`: Kalıcı Hector SLAM ızgara haritası.
     * `include/mtc_ugv_navigation/costmap.hpp`: 3D Engel ve güvenlik şişirme haritası.
   * **`mtc_ugv_control` (MAVLink Sürücüsü):**
     * `src/mavlink_driver.cpp`: ArduPilot SITL ile port 14551 üzerinden UDP RC Override haberleşmesi.
   * **`mtc_ugv_bringup` (Çalıştırma ve Derleme Betikleri):**
     * `scripts/derle.sh`: Tüm MTC düğümlerini derler.
     * `scripts/baslat.sh`: Varsayılan şerit takip düğümünü başlatır.
     * `scripts/serit_takip.sh`: Şerit takip ve Hector SLAM'i başlatır.
     * `scripts/waypoint_takip.sh`: GPS/CSV waypoint takipçisini başlatır.
     * `scripts/rviz.sh`: RViz2 görselleştiriciyi açar.
     * `scripts/mavproxy.sh`: MAVProxy konsolunu açar.

---

## 📂 Dizin Yapısı

```text
UGV/
├── sim/                                  # 💻 GAZEBO + ARDUPILOT SITL (Docker Ortamı)
│   ├── baslat.sh                         # Container'ı başlatır ve algo klasörünü içeri bağlar
│   ├── sitl.sh                           # ArduPilot SITL + MAVProxy konsolunu başlatır
│   ├── gazebo.sh                         # Gazebo fizik motorunu ve yarışma pistini açar
│   ├── rviz.sh                           # RViz2'yi başlatır
│   ├── durdur.sh                         # Simülasyon container'ını durdurur
│   └── rover_sim/                        # Robot modelleri, SDF dünyaları ve konfigürasyonlar
│
└── algo/                                 # 🧠 MTC UGV OTONOM SÜRÜŞ PAKETLERİ
    ├── CMakeLists.txt                    # ROS 2 Humble ament derleyici
    ├── package.xml                       # Paket bağımlılıkları
    ├── config/                           # aracparkur1_waypoints.csv
    └── src/
        ├── mtc_ugv_bringup/              # 🚀 BAŞLATICI VE BETİKLER
        │   ├── scripts/
        │   │   ├── derle.sh              # MTC paketlerini derler
        │   │   ├── baslat.sh             # Şerit takip algoritmasını başlatır
        │   │   ├── serit_takip.sh        # Kamera şerit takibi ve Hector SLAM
        │   │   ├── waypoint_takip.sh     # GPS/CSV waypoint takibi
        │   │   ├── rviz.sh               # RViz2 ekranını açar
        │   │   └── mavproxy.sh           # MAVProxy konsolunu açar
        │   └── launch/
        │
        ├── mtc_ugv_perception/           # 👁️ KAMERA ŞERİT ALGILAMA VE SLAM
        │   └── src/lane_follower_node.cpp
        │
        ├── mtc_ugv_navigation/           # 🧭 SEYRÜSEFER, SLAM VE COSTMAP
        │   ├── src/waypoint_follower_node.cpp
        │   └── include/mtc_ugv_navigation/
        │       ├── slam_map.hpp          # Hector SLAM /map üretici
        │       └── costmap.hpp           # 3D Engel tamponu
        │
        └── mtc_ugv_control/              # 🕹️ ARDUPILOT MAVLINK SÜRÜCÜSÜ
            ├── src/mavlink_driver.cpp
            └── include/mtc_ugv_control/mavlink_driver.hpp
```

---

## 🚀 Doğru Çalıştırma Sırası (Adım Adım)

Simülasyon ve otonom algoritmayı çalıştırmak için sırasıyla aşağıdaki adımları izleyin:

### 1. Adım: Simülasyon Konteynerini Başlatma (İlk Seferde)
```bash
cd ~/Desktop/UGV/sim
./baslat.sh
```

---

### 2. Adım: Simülasyonu Açma (2 Ayrı Terminalde)

* **Terminal 1: ArduPilot Otopilot (SITL) + MAVProxy Konsolu & Haritası**
  ```bash
  cd ~/Desktop/UGV/sim
  ./sitl.sh
  ```
  *(ArduPilot arka planda başlar; terminal doğrudan interaktif MAVProxy konsoluna dönüşür. Aracı otonom sürüşe geçirmek için bu ekrandan `mode guided` komutu verilir).*

* **Terminal 2: Gazebo Parkur Simülasyonu**
  ```bash
  cd ~/Desktop/UGV/sim
  ./gazebo.sh world:=aracparkur1
  ```
  *(Gazebo penceresi açılacak ve rover parkur başlangıç çizgisinde belirecektir. Araç fiziği `model.sdf` güncellendiğinde veya aracı başa almak istediğinizde bu terminali `Ctrl+C` ile kapatıp tekrar çalıştırın).*

---

### 3. Adım: 3D Görselleştirme (RViz2)

* **Terminal 3: RViz2**
  ```bash
  cd ~/Desktop/UGV/algo/src/mtc_ugv_bringup/scripts
  ./rviz.sh
  ```
  RViz üzerinde hazır yapılandırılmış katmanlar:
  * `/planned_path`: **Planlanan Otonom Rota** (Yeşil eğri - Trajectory Rollout),
  * `/map`: **Hector SLAM Kalıcı Izgara Haritası** (LiDAR + Kamera birleşik),
  * `/costmap/local_grid` ve `/costmap/markers`: Yerel maliyet haritası ve 3D engel küpleri,
  * `/perception/lane_debug`: Kamera şerit tespit görüntüsü,
  * `/scan`: Canlı 2D LiDAR tarama ışınları.

---

### 4. Adım: MTC Otonom Sürüş Algoritmasını Derleme ve Başlatma

* **Terminal 4: Otonom Sürüş (`lane_follower_node`)**
  ```bash
  cd ~/Desktop/UGV/algo/src/mtc_ugv_bringup/scripts

  # Kodda değişiklik yaptıysanız derleyin:
  ./derle.sh

  # Otonom sürüş düğümünü başlatın:
  ./baslat.sh
  ```

---

### 5. Adım: Aracı `GUIDED` Moda Alarak Otonom Sürüşü Başlatma

`./baslat.sh` çalıştığında haritalama ve yol planlama hemen başlar, ancak **araç `GUIDED` moda alınana kadar hareket etmez**:

1. **Terminal 1 (MAVProxy)** ekranına geçip şu komutu yazın:
   ```text
   mode guided
   ```
2. Araç `GUIDED` moda geçtiği anda otonom sürüş otomatik olarak aracı **ARM** eder ve harekete başlar (**3.0 metrede `DUR -> DÖN -> DEVAM ET`** engel kaçınma + Trajectory takibi).
3. Aracı durdurmak istediğinizde MAVProxy ekranından `mode manual` veya `mode hold` yazmanız yeterlidir.

---

### 6. Adım: Simülasyonu Kapatma

```bash
cd ~/Desktop/UGV/sim
./durdur.sh
```

---

## 📡 Temel ROS 2 Konuları (Topics)

| Konu (Topic) | Mesaj Tipi | Açıklama |
| :--- | :--- | :--- |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | ZED kamera ham renkli görüntü |
| `/perception/lane_debug` | `sensor_msgs/msg/Image` | Şerit maskesi ve merkez çizgisi debug görüntüsü |
| `/scan` | `sensor_msgs/msg/LaserScan` | 2D LiDAR engel tarama verisi |
| `/odometry` | `nav_msgs/msg/Odometry` | Aracın anlık konum ($X, Y$) ve yönelim (Yaw) bilgisi |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Hector SLAM tabanlı kalıcı ızgara haritası |
| `/costmap/markers` | `visualization_msgs/msg/MarkerArray` | 3D engel (kırmızı) ve tampon (sarı) görselleştirme |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Doğrusal hız ve açısal dönüş komutları |
| `/nav/status` | `std_msgs/msg/String` | Anlık sürüş, gaz ve yön durumu |

---

## 📄 Lisans
Bu proje [MIT Lisansı](LICENSE) kapsamında lisanslanmıştır.
