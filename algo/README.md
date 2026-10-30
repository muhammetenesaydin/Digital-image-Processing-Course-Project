# MTC UGV — Otonom İnsansız Kara Aracı Yazılımı (ROS 2 Humble & Gazebo Harmonic)

Bu dizin (`algo/`), **MTC UGV** insansız kara aracının **Gazebo Harmonic + ArduPilot Rover SITL** üzerinde çalışan **ROS 2 Humble (C++)** otonom sürüş, sensör füzyonu (LiDAR + ZED Kamera), **Hector SLAM (`/map`)**, **Birleşik Maliyet Haritası (`/costmap/local_grid`)**, **Trajectory Rollout Yol Planlayıcı (`/planned_path`)** ve **GUIDED Mod Otonom Kontrol** paketlerini içerir.

---

## 🚀 Çalıştırma Rehberi

Tüm başlatma betikleri ana çalışma dizininde (`~/Desktop/UGV/`) toplanmıştır:

```bash
cd ~/Desktop/UGV
```

### 1. Terminal: ArduPilot SITL + MAVProxy Konsolu
```bash
./sitl.sh
```
> SITL otopilotunu arka planda başlatır ve aynı ekranda interaktif MAVProxy konsolunu ve haritasını açar.

### 2. Terminal: Gazebo Parkur Simülasyonu
```bash
./gazebo.sh
```
> Gazebo Harmonic simülasyonunu ve `aracparkur1` pistini açar.

### 3. Terminal: RViz2 Görselleştirici
```bash
./rviz.sh
```
> Planlanan yeşil rota (`/planned_path`), SLAM haritası (`/map`) ve kamera/lidar verilerini gösterir.

### 4. Terminal: Otonom Sürüş Düğümü (`baslat.sh`)
```bash
./baslat.sh
```
*(Değişiklik yaptıysanız önce `./derle.sh` çalıştırabilirsiniz).*

### 5. Sürüşü Başlatma
1. Terminaldeki (MAVProxy) ekrana `mode guided` yazın. Araç otomatik olarak ARM olup otonom sürüşe başlar.

---

## 🧠 Otonom Sürüş ve Engelden Kaçma Mantığı (`DUR -> DÖN -> DEVAM ET`)

[lane_follower_node.cpp](src/mtc_ugv_perception/src/lane_follower_node.cpp) ve [local_planner.hpp](src/mtc_ugv_navigation/include/mtc_ugv_navigation/local_planner.hpp) içerisinde çalışan mimari:

1. **Birleşik Haritalama (Sensör Füzyonu):**
   * **LiDAR (`/scan`):** Fiziksel engelleri tespit eder.
   * **ZED Kamera (`/camera/image_raw`):** HSV filtresi ve IPM ile şerit çizgilerini metrik koordinatlara çevirir.
   * `WorldGrid` kalıcı hafızası ile kameranın kör noktasındaki çizgiler hafızada tutulur.
2. **Trajectory Rollout Yol Planlayıcı (`/planned_path`):**
   * 41 farklı eğrilikte yay taranarak en güvenli rota seçilir ve yeşil çizgi (`/planned_path`) olarak yayınlanır.
   * Koridor yönelim referansı (`get_corridor_ref`) sayesinde araç engeli geçtikten sonra hızla şerit merkezine geri döner.
3. **3 Adımlı Kesin Engel Kaçınma Durum Makinesi:**
   * **1. Adım — `DUR`:** Aracın ön koridorunda 3.0 m mesafede duba/engel görüldüğünde aktif frenleme ile durur (`v = 0, w = 0`).
   * **2. Adım — `DÖN`:** Engelin şerit içindeki konumuna göre daima şerit içine doğru döner (`v = 0, w = pivot_rate`).
   * **3. Adım — `DEVAM ET`:** Ön koridor açıldığında tekrar ileri sürüşe ve şerit/rota takibine devam eder.

---

## ⚙️ Parametre Ayarları (`algo/config/arac_ayarlari.yaml`)

| Parametre | Varsayılan | Açıklama |
| :--- | :--- | :--- |
| `obstacle_stop_dist` | `3.00` | Engel görünce durma mesafesi (metre) |
| `cruise_speed_mps` | `1.50` | Açık yolda seyir hızı (m/s) |
| `min_speed_mps` | `0.60` | Engele yaklaşırken / virajda taban hız (m/s) |
| `pivot_rate_rps` | `1.00` | `DÖN` adımında yerinde dönüş hızı (rad/s) |
| `stop_hold_s` | `0.50` | `DUR` adımında dönmeye başlamadan önceki bekleme (sn) |
