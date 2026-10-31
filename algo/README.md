# MTC UGV — Otonom İnsansız Kara Aracı Yazılımı (ROS 2 Humble & Gazebo Harmonic)

Bu dizin (`algo/`), **MTC UGV** insansız kara aracının **Gazebo Harmonic + ArduPilot Rover SITL** üzerinde çalışan **ROS 2 Humble (C++)** otonom sürüş, sensör füzyonu (LiDAR + ZED Kamera), **Hector SLAM (`/map`)**, **Birleşik Maliyet Haritası (`/costmap/local_grid`)**, **Trajectory Rollout Yol Planlayıcı (`/planned_path`)** ve **GUIDED Mod Otonom Kontrol** paketlerini içerir.

---

## 🚀 Adım Adım Nereden ve Nasıl Başlatılır?

Sistemi sıfırdan başlatmak için **4 ayrı terminal** açıp aşağıdaki komutları sırasıyla çalıştırın:

### 0. Adım: Docker Konteynerini Başlatma (Eğer çalışmıyorsa ilk kez çalıştırın)
```bash
cd ~/Desktop/UGV/sim
./baslat.sh
```
*(Konteyneri tamamen kapatmak isterseniz: `cd ~/Desktop/UGV/sim && ./durdur.sh`)*

---

### 1. Terminal: ArduPilot SITL + MAVProxy Konsolu
Otopilotu ve MAVProxy komut ekranını başlatır:
```bash
cd ~/Desktop/UGV/sim
./sitl.sh
```
> **Not:** ArduPilot hazır olduğunda bu terminalde `MANUAL>` veya `GUIDED>` şeklinde MAVProxy komut satırı görünür. Aracı otonom sürüşe geçirmek için bu ekrandan **`mode guided`** komutunu vereceksiniz.

---

### 2. Terminal: Gazebo Simülasyonu (Yarışma Parkuru)
Gazebo fizik motorunu, 6 tekerlekli `wildthumper` aracını ve `aracparkur1` pistini açar:
```bash
cd ~/Desktop/UGV/sim
./gazebo.sh world:=aracparkur1
```
> **Önemli:** Araç fiziğinde (`model.sdf`) değişiklik yapıldığında veya aracı başlangıç noktasına sıfırlamak istediğinizde bu terminali `Ctrl+C` ile kapatıp tekrar `./gazebo.sh world:=aracparkur1` komutuyla başlatın.

---

### 3. Terminal: RViz2 Görselleştirme (Harita ve Planlanan Yeşil Rota)
Birleşik haritayı (`/map` ve `/costmap/local_grid`), LiDAR taramasını (`/scan`), kamera şerit görüntüsünü (`/perception/lane_debug`) ve planlanan yeşil yolu (`/planned_path`) görmek için:
```bash
cd ~/Desktop/UGV/algo/src/mtc_ugv_bringup/scripts
./rviz.sh
```

---

### 4. Terminal: Otonom Sürüş Algoritmasını Derleme ve Başlatma
Otonom sürüş düğümünü (`lane_follower_node`) derlemek ve çalıştırmak için:
```bash
cd ~/Desktop/UGV/algo/src/mtc_ugv_bringup/scripts

# 1) Kodu derle (yalnızca kodda değişiklik olduğunda gerekir):
./derle.sh

# 2) Otonom sürüş düğümünü başlat:
./baslat.sh
```

---

### 5. Adım: Aracı Otonom Sürüşe Geçirme (`GUIDED` Mod)
`./baslat.sh` çalıştığında düğüm haritalamayı ve yol planlamayı hemen başlatır ancak **siz aracı `GUIDED` moda alana kadar tekerleklere hareket komutu göndermez**:

1. **1. Terminaldeki (MAVProxy)** ekrana tıklayın ve şu komutu yazıp `Enter`'a basın:
   ```text
   mode guided
   ```
2. Araç `GUIDED` moda geçtiği anda `lane_follower_node` bunu otomatik algılar, aracı **ARM** eder ve otonom sürüşe başlar!
3. Aracı istediğiniz an durdurmak için MAVProxy terminalinde:
   ```text
   mode manual
   ```
   veya `mode hold` yazmanız yeterlidir; otonom sürüş anında bekleme moduna geçer.

---

## 🧠 Otonom Sürüş ve Engelden Kaçma Mantığı (`DUR -> DÖN -> DEVAM ET`)

[lane_follower_node.cpp](src/mtc_ugv_perception/src/lane_follower_node.cpp) ve [local_planner.hpp](src/mtc_ugv_navigation/include/mtc_ugv_navigation/local_planner.hpp) içerisinde çalışan mimari:

1. **Birleşik Haritalama (Sensör Füzyonu):**
   * **LiDAR (`/scan`):** Fiziksel engelleri tespit eder.
   * **ZED Kamera (`/camera/image_raw`):** HSV filtresi ve ters perspektif izdüşümü (IPM) ile şerit çizgilerini metrik koordinatlara çevirir.
   * Her iki sensör verisi hem $16\text{ m} \times 16\text{ m}$ yerel maliyet haritasında (`/costmap/local_grid`) hem de kalıcı Hector SLAM haritasında (`/map`) birleştirilir.
2. **Trajectory Rollout Yol Planlayıcı (`/planned_path`):**
   * Aracın önünde $5.0\text{ m}$ uzunluğunda 41 farklı eğrilikte ($k \in [-0.85, +0.85]\text{ m}^{-1}$) aday yay (arc) üretilir, maliyet haritası üzerinde çarpışma ve açıklık kontrolü yapılarak en güvenli rota seçilir ve RViz'de yeşil çizgi (`/planned_path`) olarak yayınlanır.
3. **3 Adımlı Kesin Engel Kaçınma Durum Makinesi:**
   * **1. Adım — `DUR`:** Aracın ön koridorunda $3.0\text{ m}$ (`obstacle_stop_dist`) mesafede engel görüldüğünde araç aktif frenleme ile tam $3.0\text{ m}$ sınırında durur (`v = 0, w = 0`).
   * **2. Adım — `DÖN`:** Araç tamamen durduktan sonra sol ve sağ açıklığı karşılaştırır; açık olan yöne (`SOL` veya `SAĞ`) olduğu yerde (skid-steer pivot) döner (`v = 0, w = pivot_rate`).
   * **3. Adım — `DEVAM ET`:** Ön koridor açıldığında (`On Engel >= 3.35m` ve planlanan yeşil rota açık olduğunda) tekrar ileri sürüşe ve şerit/rota takibine devam eder.

---

## ⚙️ Parametre Ayarları (`algo/config/arac_ayarlari.yaml`)

Tüm hız, mesafe ve kamera eşik değerlerini kod derlemeden [arac_ayarlari.yaml](config/arac_ayarlari.yaml) dosyasından değiştirebilirsiniz:

| Parametre | Varsayılan | Açıklama |
| :--- | :--- | :--- |
| `obstacle_stop_dist` | `3.00` | Engel görünce durma mesafesi (metre) |
| `cruise_speed_mps` | `1.50` | Açık yolda seyir hızı (m/s) |
| `min_speed_mps` | `0.60` | Engele yaklaşırken / virajda minimum hız (m/s) |
| `pivot_rate_rps` | `1.00` | `DÖN` adımında yerinde dönüş hızı (rad/s) |
| `stop_hold_s` | `0.50` | `DUR` adımında dönmeye başlamadan önce bekleme süresi (sn) |

---

## 📂 Paket ve Betik Yapısı (`algo/`)

```text
algo/
├── config/
│   ├── arac_ayarlari.yaml                # Hız, engel durma mesafesi (3.0m) ve sürüş ayarları
│   └── aracparkur1_waypoints.csv         # Waypoint modu için örnek rota koordinatları
└── src/
    ├── mtc_ugv_bringup/scripts/          # Çalıştırma ve derleme betikleri
    │   ├── derle.sh                      # Konteyner içinde ROS 2 paketlerini derler
    │   ├── baslat.sh                     # lane_follower_node otonom sürüş düğümünü başlatır
    │   ├── rviz.sh                       # RViz2 ekranını açar
    │   ├── mavproxy.sh                   # Ek MAVProxy konsolu açar
    │   └── waypoint_takip.sh             # GPS/CSV waypoint takipçisini başlatır
    ├── mtc_ugv_perception/               # Kamera şerit algılama + LiDAR + Sürüş durum makinesi
    │   └── src/lane_follower_node.cpp
    ├── mtc_ugv_navigation/               # SLAM (/map), Costmap ve Trajectory Rollout Planner
    │   └── include/mtc_ugv_navigation/
    │       ├── local_planner.hpp         # Yay tabanlı (Arc/DWA) yerel yol planlayıcı
    │       ├── costmap.hpp               # Birleşik yerel maliyet haritası
    │       └── slam_map.hpp              # Kalıcı Hector SLAM haritası
    └── mtc_ugv_control/                  # ArduPilot MAVLink sürücüsü (GUIDED mod & telemetri)
        ├── include/mtc_ugv_control/mavlink_driver.hpp
        └── src/mavlink_driver.cpp
```
