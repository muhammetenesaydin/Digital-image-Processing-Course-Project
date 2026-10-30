# 🚀 UGV: Otonom Sürüş, Şerit Takibi, Hector SLAM ve Simülasyon Platformu

Bu depo, insansız kara aracının (UGV) **Gazebo Harmonic + ArduPilot SITL** simülasyon ortamında gerçek zamanlı **Kamera Tabanlı Şerit Takibi, Hector SLAM Haritalama (`/map`), LiDAR Engelden Kaçma ve Otonom Seyrüsefer** yapabilmesi için geliştirilmiş entegre çalışma alanıdır.

Tüm başlatma betikleri **ana dizinde (`~/Desktop/UGV/`)** tek bir çatı altında toplanmıştır. Dizinler arasında gezinmenize gerek kalmadan tüm sistemi doğrudan ana dizinden yönetebilirsiniz.

---

## 📌 Mimari ve Sürüş Modları

Sistem Docker konteyneri (`rover_sim`) ve ana makine arasındaki köprü üzerinden çalışır:

1. **`sim/` (Simülasyon Katmanı):**
   * **Gazebo Harmonic:** Aracın fiziksel dünyası, 6 tekerlek dinamiği, ZED kamera (`/camera/image_raw`) ve 2D LiDAR (`/scan`) sensör simülasyonu.
   * **ArduPilot SITL + MAVProxy:** Aracın otopilot beyni ve interaktif MAVProxy telemetri/harita konsolu (`./sitl.sh`).
   * **Yarışma Parkuru:** `aracparkur1.sdf` pisti (`./gazebo.sh`).

2. **`algo/` (MTC UGV Otonom Paket Mimarisi - ROS 2 Humble / C++):**
   * **`mtc_ugv_perception` (`lane_follower_node` - Varsayılan):**
     * Kamera (`/camera/image_raw`) görüntüsünden beyaz ve sarı pist şeritlerini HSV uzayında filtreler.
     * `WorldGrid` kalıcı şerit hafızası ile kör noktaları ve geride kalan çizgileri hatırlar.
     * LiDAR (`/scan`) ile duba ve engelleri tespit eder.
     * **3 Adımlı Engel Kaçınma (`DUR -> DÖN -> DEVAM ET`):** Engele 3 metre kala aktif frenle durur, şerit içine doğru döner ve önü açılınca yoluna devam eder.
     * Kalıcı **Hector SLAM** ızgara haritasını (`/map`) oluşturur.
   * **`mtc_ugv_navigation` (Trajectory Planner / DWA):**
     * `local_planner.hpp`: 41 farklı yay eğriliği tarayarak en güvenli rotayı planlar ve yeşil yol (`/planned_path`) olarak yayınlar.
     * `costmap.hpp`: 3D Engel tamponu ve güvenlik şişirmesi.
   * **`mtc_ugv_control` (MAVLink Sürücüsü):**
     * `mavlink_driver.cpp`: ArduPilot ile UDP portu 14551 üzerinden doğrudan GUIDED mod komutları ve telemetri alışverişi.

---

## 🚀 Başlatma Kılavuzu (Tek Dizin, 4 Terminal)

Docker konteyneri arka planda çalışmıyorsa betikler onu **otomatik olarak başlatır**. Tüm komutları doğrudan ana dizinden (`cd ~/Desktop/UGV`) çalıştırabilirsiniz:

```bash
cd ~/Desktop/UGV
```

### 1. Terminal: Otopilot (ArduPilot SITL + MAVProxy Konsolu & Haritası)
```bash
./sitl.sh
```
> ArduPilot SITL arka planda başlar ve aynı terminal penceresinde interaktif **MAVProxy** konsolu ile haritası açılır. Aracı otonom sürüşe geçirmek için bu ekrandan `mode guided` komutu verilecektir.

---

### 2. Terminal: Gazebo Parkur Simülasyonu
```bash
./gazebo.sh
```
> Gazebo Harmonic açılır ve rover `aracparkur1` yarışma pistinin başlangıç çizgisinde belirir.

---

### 3. Terminal: 3D Görselleştirme (RViz2)
```bash
./rviz.sh
```
> RViz2 üzerinde hazır yapılandırılmış katmanlar:
> * `/planned_path`: **Planlanan Yeşil Otonom Rota** (Trajectory Rollout)
> * `/map`: **Hector SLAM Kalıcı Haritası**
> * `/costmap/local_grid`: Yerel maliyet haritası
> * `/perception/lane_debug`: Kamera şerit tespit overlay görüntüsü
> * `/scan`: Canlı 2D LiDAR ışınları

---

### 4. Terminal: Otonom Sürüş Düğümü (`baslat.sh`)
```bash
# Kodda değişiklik yaptıysanız derleyin:
./derle.sh

# Otonom sürüşü başlatın:
./baslat.sh
```
*(GPS/CSV waypoint modu için: `./baslat.sh waypoint`)*

---

### 🏁 5. Adım: Sürüşü Başlatma (`mode guided`)

`./baslat.sh` çalıştığında haritalama başlar ancak **araç `GUIDED` moda alınana kadar tekerleklere komut verilmez**:

1. **1. Terminaldeki (MAVProxy)** ekrana gelin ve yazın:
   ```text
   mode guided
   ```
2. Araç otomatik olarak **ARM** edilir ve planlanan yeşil rotayı takip ederek sürüşe başlar. Engele 3 metre kala **DUR -> DÖN -> DEVAM ET** adımlarını uygulayarak engeli aşar.
3. Aracı durdurmak istediğinizde yine MAVProxy ekranına `mode manual` veya `mode hold` yazabilirsiniz.

---

### 🛑 Simülasyonu Kapatma
```bash
./durdur.sh          # Süreçleri durdurur
./durdur.sh --kapat  # Docker konteynerini tamamen kapatır
```

---

## 🛠️ Ana Dizin Betik Tablosu

| Betik | Görevi |
| :--- | :--- |
| **`./sitl.sh`** | ArduPilot SITL + MAVProxy konsolunu ve canlı haritasını tek pencerede başlatır. |
| **`./gazebo.sh`** | Gazebo Harmonic simülasyonunu (`aracparkur1`) başlatır. |
| **`./baslat.sh`** | MTC UGV otonom sürüş düğümünü (`lane_follower_node`) başlatır. |
| **`./rviz.sh`** | RViz2 ekranını ve görselleştirme katmanlarını açar. |
| **`./derle.sh`** | ROS 2 paketlerini derler (`colcon/cmake`). |
| **`./durdur.sh`** | Simülasyon süreçlerini ve konteyneri durdurur. |
| **`./git.sh`** | Hızlı git add / commit / push yardımcısı. |

---

## 📡 Temel ROS 2 Konuları (Topics)

| Konu (Topic) | Mesaj Tipi | Açıklama |
| :--- | :--- | :--- |
| `/planned_path` | `nav_msgs/msg/Path` | Planlanan otonom yeşil sürüş rotası |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | ZED kamera ham renkli görüntü |
| `/perception/lane_debug` | `sensor_msgs/msg/Image` | Şerit maskesi ve merkez çizgisi debug görüntüsü |
| `/scan` | `sensor_msgs/msg/LaserScan` | 2D LiDAR engel tarama verisi |
| `/odometry` | `nav_msgs/msg/Odometry` | Aracın anlık konum ($X, Y$) ve yönelim (Yaw) bilgisi |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Hector SLAM tabanlı kalıcı ızgara haritası |
| `/costmap/local_grid` | `nav_msgs/msg/OccupancyGrid` | Birleşik yerel maliyet haritası |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Doğrusal hız ve açısal dönüş komutları |
| `/nav/status` | `std_msgs/msg/String` | Anlık sürüş, mod ve engel durumu |

---

## 📄 Lisans
Bu proje [MIT Lisansı](LICENSE) kapsamında lisanslanmıştır.
