# 🚀 UGV: Otonom Sürüş, Engelden Kaçma ve Simülasyon Platformu

Bu depo, insansız kara aracının (UGV) **Gazebo Harmonic + ArduPilot SITL** simülasyon ortamında gerçek zamanlı **LiDAR engel algılama, katmanlı Costmap (haritalama) ve otonom waypoint seyrüseferi** yapabilmesi için geliştirilmiş entegre çalışma alanıdır.

---

## 📌 Mimari ve Çalışma Mantığı

Sistem iki ana bileşenin Docker üzerinden haberleşmesiyle çalışır:

1. **`sim/` (Simülasyon Katmanı):**
   * **Gazebo Harmonic:** Aracın fiziksel dünyası, tekerlek dinamiği, kamera ve LiDAR sensör simülasyonu.
   * **ArduPilot SITL:** Aracın otopilot beyni.
   * **Yarışma Parkuru:** `aracparkur1.sdf` pisti.
2. **`algo/` (Otonom Sürüş ve Karar Katmanı - ROS 2 Humble / C++):**
   * Simülasyondan gelen `/scan` (LiDAR) ve `/odometry` verilerini okur.
   * **Costmap:** Engellerin etrafına güvenlik şişirmesi ($40\text{ cm}$ tampon) örer.
   * **Engelden Kaçış (Potential Field):** Önüne engel çıktığında mesafeye göre hızını düşürür, engelsiz sektöre doğru kavis çizer, engel geçilince ana rotaya döner.
   * **MAVLink Köprüsü:** Port `14551` üzerinden sanal Pixhawk'a direksiyon ve gaz PWM değerlerini göndererek aracı sürer.

---

## 📂 Dizin Yapısı

```text
UGV/
├── sim/                     # 💻 GAZEBO + ARDUPILOT SITL (Docker Ortamı)
│   ├── baslat.sh                  # Container'ı başlatır ve algo klasörünü içeri bağlar
│   ├── sitl.sh                    # ArduPilot Rover SITL otopilotunu başlatır
│   ├── gazebo.sh                  # Gazebo fizik motorunu ve yarışma pistini açar
│   ├── rviz.sh                    # RViz2 görselleştiriciyi açar
│   ├── mavproxy.sh                # Otopilot telemetri konsolunu açar
│   ├── durdur.sh                  # Simülasyonu durdurur
│   ├── docker-compose.yml         # GPU destekli Docker konteyner yapılandırması
│   └── rover_sim/                 # Robot modelleri, SDF dünyaları ve konfigürasyonlar
│
├── algo/                    # 🧠 OTONOM ALGORİTMA PAKETİ (ROS 2 Humble / C++)
│   ├── src/                       # waypoint_follower_node.cpp, mavlink_driver.cpp
│   ├── include/algo/              # costmap.hpp, mavlink_driver.hpp
│   ├── config/                    # aracparkur1_waypoints.csv (Parkur rota koordinatları)
│   ├── derle.sh                   # algo paketini konteyner içinde derler
│   ├── calistir.sh                # algo düğümünü konteyner içinde başlatır
│   ├── CMakeLists.txt             # ament_cmake derleme dosyası
│   └── package.xml                # ROS 2 bağımlılık tanımları
│
├── 1_derle.sh               # Kök dizinden algo'yu derler (./algo/derle.sh çağırır)
├── 2_algo_baslat.sh         # Kök dizinden sürüş algoritmasını başlatır
├── 3_rviz.sh                # Kök dizinden RViz2'yi başlatır
└── .gitignore               # Git filtreleme kuralları
```

---

## 🚀 Doğru Çalıştırma Sırası (Adım Adım)

Simülasyon ve otonom algoritmayı çalıştırmak için sırasıyla aşağıdaki adımları izleyin:

### 1. Adım: Simülasyon Konteynerini Başlatma (Tek Seferlik)
```bash
cd ~/Desktop/UGV/sim
./baslat.sh
```
*(Bu işlem Docker container'ını arka planda ayağa kaldırır ve `algo` klasörünü içeri bağlar).*

---

### 2. Adım: Simülasyonu Açma (2 Ayrı Terminalde)

* **Terminal 1: ArduPilot Otopilot (SITL) + MAVProxy Konsolu & Haritası**
  ```bash
  cd ~/Desktop/UGV/sim
  ./sitl.sh
  ```
  *(ArduPilot arka planda başlar; terminal doğrudan interaktif MAVProxy konsoluna dönüşür, telemetri paneli ve canlı Map haritası otomatik açılır).*

* **Terminal 2: Gazebo Parkur Simülasyonu**
  ```bash
  cd ~/Desktop/UGV/sim
  ./gazebo.sh world:=aracparkur1
  ```
  *(Gazebo penceresi açılacak ve rover parkur başlangıç çizgisinde belirecektir).*

---

### 3. Adım: `algo`yu Derleme ve Aracı Sürme

* **Terminal 3: Otonom Sürüş Düğümü**
  ```bash
  cd ~/Desktop/UGV

  # Kodda değişiklik yaptıysanız önce derleyin:
  ./1_derle.sh

  # Algoritmayı başlatın (Aracı sürmeye başlar):
  ./2_algo_baslat.sh
  ```

---

### 4. Adım: 3D Görselleştirme (RViz2 - İsteğe Bağlı)

* **Terminal 4: RViz**
  ```bash
  cd ~/Desktop/UGV
  ./3_rviz.sh
  ```
  RViz üzerinde:
  * `/costmap/local_grid`: 2D Engel ve tampon haritasını,
  * `/costmap/markers`: Kırmızı engel ve sarı güvenlik küplerini,
  * `/nav/avoidance_debug`: Yeşil (hedef) ve Kırmızı (kaçış) yön oklarını,
  * `/scan`: Canlı LiDAR ışınlarını izleyebilirsiniz.

---

### 5. Adım: Simülasyonu Kapatma

İşiniz bittiğinde tüm simülasyonu kapatmak için:
```bash
cd ~/Desktop/UGV/sim
./durdur.sh
```

---

## 📡 Temel ROS 2 Konuları (Topics)

| Konu (Topic) | Mesaj Tipi | Açıklama |
| :--- | :--- | :--- |
| `/scan` | `sensor_msgs/msg/LaserScan` | Simülasyondaki 2D LiDAR taraması |
| `/odometry` | `nav_msgs/msg/Odometry` | Aracın anlık konum ($X, Y$) ve yönelim (Yaw) bilgisi |
| `/costmap/local_grid` | `nav_msgs/msg/OccupancyGrid` | LiDAR verisiyle oluşturulan $16\text{m} \times 16\text{m}$ yerel engel haritası |
| `/costmap/markers` | `visualization_msgs/msg/MarkerArray` | RViz için 3D renkli engel küpleri |
| `/nav/avoidance_debug` | `visualization_msgs/msg/MarkerArray` | Yeşil (Hedef Yönü) ve Kırmızı (Kaçış Yönü) okları |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Üretilen doğrusal hız ve açısal dönüş komutları |
| `/nav/status` | `std_msgs/msg/String` | Aktif waypoint ve hedefe kalan mesafe bildirimi |

---

## 📄 Lisans
Bu proje [MIT Lisansı](LICENSE) kapsamında lisanslanmıştır.
