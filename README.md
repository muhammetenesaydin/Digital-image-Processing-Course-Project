# UGV: Otonom Surus, Serit Takibi, Hector SLAM ve Simulasyon Platformu

Bu depo, insansiz kara aracinin (UGV) Gazebo Harmonic + ArduPilot SITL simulasyon ortaminda gercek zamanli Kamera Tabanli Serit Takibi, Hector SLAM Haritalama (/map), LiDAR Engelden Kacma ve Otonom Seyrusefer yapabilmesi icin gelistirilmis entegre calisma alanidir.

Tum baslatma betikleri ana dizinde (~/Desktop/UGV/) tek bir cati altinda toplanmistir. Dizinler arasinda gezinmeye gerek kalmadan tum sistem dogrudan ana dizinden yonetilebilir.

---

## Sistem Gorselleri

![Gazebo Simulasyonu, Parkur ve RViz2 Gorsellestirme](asset/Screenshot%20from%202026-10-30%2021-32-38.png)

![Coklu Terminal Isleyisi ve Maliyet Haritasi](asset/Screenshot%20from%202026-10-29%2021-15-11.png)

![Insansiz Kara Araci Modeli](asset/Screenshot%20from%202026-10-20%2021-52-31.png)

---

## Mimari ve Surus Modlari

Sistem Docker konteyneri (rover_sim) ve ana makine arasindaki kopru uzerinden calisir:

1. sim/ (Simulasyon Katmani):
   * Gazebo Harmonic: Aracin fiziksel dunyasi, 6 tekerlek dinamigi, ZED kamera (/camera/image_raw) ve 2D LiDAR (/scan) sensor simulasyonu.
   * ArduPilot SITL + MAVProxy: Aracin otopilot beyni ve interaktif MAVProxy telemetri/harita konsolu (./sitl.sh).
   * Yarisma Parkuru: aracparkur1.sdf pisti (./gazebo.sh).

2. algo/ (MTC UGV Otonom Paket Mimarisi - ROS 2 Humble / C++):
   * mtc_ugv_perception (lane_follower_node - Varsayilan):
     * Kamera (/camera/image_raw) goruntusunden beyaz ve sari pist seritlerini HSV uzayinda filtreler.
     * WorldGrid kalici serit hafizasi ile kor noktalari ve geride kalan cizgileri hatirlar.
     * LiDAR (/scan) ile duba ve engelleri tespit eder.
     * 3 Adimli Engel Kacinma (DUR -> DON -> DEVAM ET): Engele 3 metre kala aktif frenle durur, serit icine dogru doner ve onu acilinca yoluna devam eder.
     * Kalici Hector SLAM izgara haritasini (/map) olusturur.
   * mtc_ugv_navigation (Trajectory Planner / DWA):
     * local_planner.hpp: 41 farkli yay egriligi tarayarak en guvenli rotayi planlar ve yesil yol (/planned_path) olarak yayinlar.
     * costmap.hpp: Engel tamponu ve guvenlik sisirmesi.
   * mtc_ugv_control (MAVLink Surucusu):
     * mavlink_driver.cpp: ArduPilot ile UDP portu 14551 uzerinden dogrudan GUIDED mod komutlari ve telemetri alisverisi.

---

## Ilk Kurulum (Docker Imajinin Derlenmesi)

Projeyi sifirdan kuruyorsaniz veya Docker imajini derlemek istiyorsaniz dogrudan ana dizinden su betigi calistirmaniz yeterlidir:

```bash
cd ~/Desktop/UGV
./kurulum.sh
```

`kurulum.sh` Neler Yapar?
1. 7 Asamali Donanim/Yazilim On Kontrolu: Docker, Docker Compose v2, kullanici yetkisi (docker grubu), NVIDIA surucusu (nvidia-smi), NVIDIA Container Toolkit (nvidia-ctk), bos disk alani (en az 15-20 GB) ve DISPLAY grafik ayarini test eder. Eksik bir sey varsa hatayi ve cozum terminal komutunu soyler.
2. Docker Imaj Derlemesi: On kontroller basariliysa docker compose build komutunu tetikleyerek ROS 2 Humble + Gazebo Harmonic + ArduPilot Rover SITL + MAVProxy + Micro-ROS DDS paketlerinin tamamini iceren rover_sim:latest imajini derler (Ilk derleme ~20-30 dakika surer).
3. GPU'suz (Sadece CPU) Sistemler Icin: NVIDIA ekran karti olmayan bir makinede kurulum yapmak icin:
   ```bash
   COMPOSE_FILE=docker-compose.nogpu.yml ./kurulum.sh
   ```

---

## Baslatma Kilavuzu (Tek Dizin, 4 Terminal)

Docker konteyneri arka planda calismiyorsa betikler onu otomatik olarak baslatir. Tum komutlari dogrudan ana dizinden (cd ~/Desktop/UGV) calistirabilirsiniz:

```bash
cd ~/Desktop/UGV
```

### 1. Terminal: Otopilot (ArduPilot SITL + MAVProxy Konsolu & Haritasi)
```bash
./sitl.sh
```
> ArduPilot SITL arka planda baslar ve ayni terminal penceresinde interaktif MAVProxy konsolu ile haritasi acilir. Araci otonom suruse gecirmek icin bu ekrandan `mode guided` komutu verilecektir.

---

### 2. Terminal: Gazebo Parkur Simulasyonu
```bash
./gazebo.sh
```
> Gazebo Harmonic acilir ve rover `aracparkur1` yarisma pistinin baslangic cizgisinde belirir.

---

### 3. Terminal: 3D Gorsellestirme (RViz2)
```bash
./rviz.sh
```
> RViz2 uzerinde hazir yapilandirilmis katmanlar:
> * `/planned_path`: Planlanan Yesil Otonom Rota (Trajectory Rollout)
> * `/map`: Hector SLAM Kalici Haritasi
> * `/costmap/local_grid`: Yerel maliyet haritasi
> * `/perception/lane_debug`: Kamera serit tespit overlay goruntusu
> * `/scan`: Canli 2D LiDAR isinlari

---

### 4. Terminal: Otonom Surus Dugumu (baslat.sh)
```bash
# Kodda degisiklik yaptiysaniz derleyin:
./derle.sh

# Otonom surusu baslatin:
./baslat.sh
```
*(GPS/CSV waypoint modu icin: `./baslat.sh waypoint`)*

---

### 5. Adim: Surusu Baslatma (mode guided)

`./baslat.sh` calistiginda haritalama baslar ancak arac GUIDED moda alinana kadar tekerleklere komut verilmez:

1. 1. Terminaldeki (MAVProxy) ekrana gelin ve yazin:
   ```text
   mode guided
   ```
2. Arac otomatik olarak ARM edilir ve planlanan yesil rotayi takip ederek suruse baslar. Engele 3 metre kala DUR -> DON -> DEVAM ET adimlarini uygulayarak engeli asar.
3. Araci durdurmak istediginizde yine MAVProxy ekranina `mode manual` veya `mode hold` yazabilirsiniz.

---

### Simulasyonu Kapatma
```bash
./durdur.sh          # Surecleri durdurur
./durdur.sh --kapat  # Docker konteynerini tamamen kapatir
```

---

## Ana Dizin Betik Tablosu

| Betik | Gorevi |
| :--- | :--- |
| **`./kurulum.sh`** | 7 on kontrolu yapar ve `rover_sim:latest` Docker imajini derler. |
| **`./sitl.sh`** | ArduPilot SITL + MAVProxy konsolunu ve canli haritasini tek pencerede baslatir. |
| **`./gazebo.sh`** | Gazebo Harmonic simulasyonunu (`aracparkur1`) baslatir. |
| **`./baslat.sh`** | MTC UGV otonom surus dugumunu (`lane_follower_node`) baslatir. |
| **`./rviz.sh`** | RViz2 ekranini ve gorsellestirme katmanlarini acar. |
| **`./derle.sh`** | ROS 2 paketlerini derler (`colcon/cmake`). |
| **`./durdur.sh`** | Simulasyon sureclerini ve konteyneri durdurur. |
| **`./git.sh`** | Hizli git add / commit / push yardimcisi. |

---

## OTONOM SURUS DUGUMU DETAYLI KOD ANALIZI

Ana Kaynak Dosyasi: [lane_follower_node.cpp](algo/src/mtc_ugv_perception/src/lane_follower_node.cpp)

Bu dugum, tum sensor verilerini toplayip kararlari ureten ve motorlara komut gonderen ana merkezdir.

### 1. Kutuphaneler ve Bagli Moduller (Satir 1 - 35)
* Satir 1-9: Bellek, zamanlayici, matematik ve thread senkronizasyonu (`<memory>`, `<chrono>`, `<mutex>`).
* Satir 11-22: ROS 2 mesaj tipleri (`sensor_msgs`, `nav_msgs`, `geometry_msgs`, `visualization_msgs`).
* Satir 24-25: OpenCV goruntu isleme kutuphanesi ve `cv_bridge`.
* Satir 27-31: Dugume baglanan alt kutuphaneler:
  * `mtc_ugv_control/mavlink_driver.hpp`: ArduPilot UDP iletisim surucusu.
  * `mtc_ugv_navigation/slam_map.hpp`: 2D kalici SLAM haritasi.
  * `mtc_ugv_navigation/costmap.hpp`: 160x160 birlesik yerel engel izgarasi.
  * `mtc_ugv_navigation/local_planner.hpp`: Trajectory Rollout (41 yaylik DWA) planlayici.
  * `mtc_ugv_perception/lane_perception.hpp`: Kamera modeli, IPM (kus bakisi) ve HSV filtreleme.

---

### 2. Dugum Yapici Fonksiyonu (Constructor, Satir 37 - 104)
* Satir 41-44: `init_parameters()` cagrilaraq YAML dosyasindaki hiz, fren ve esik degerleri okunur.
* Satir 46-47: 
  * `costmap_`: 16m x 16m (160x160 hucre, hucre basina 0.1m) boyutunda yerel harita olusturulur.
  * `slam_map_`: 80m x 80m kalici Hector SLAM haritasi olusturulur.
* Satir 50-65: Planlayici guvenlik yaricaplari belirlenir:
  * `r_lane = 0.55m`: Serit cizgisi sert siniri (aracin serit disina tasmasini engeller).
  * `r_obstacle = 0.70m`: Engel carpisma yaricapi.
  * `safe_obstacle = 2.20m`: Engele yaklasirken yumusak kacinma bolgesi.
* Satir 68-79 (Abonelikler / Subscribers):
  * `/odometry` -> `odom_callback` (Arac konumu, hizi ve pusula acisi).
  * `/scan` -> `scan_callback` (2D LiDAR lazer taramasi).
  * `/camera/image_raw` -> `image_callback` (ZED kamera renkli goruntusu).
* Satir 81-88 (Yayincilar / Publishers):
  * `/planned_path`: Secilen yesil otonom rota (RViz).
  * `/costmap/local_grid`: Mor renkli birlesik engel haritasi (RViz).
  * `/map`: Kalici SLAM haritasi.
  * `/perception/lane_debug`: Kamera serit tespit overlay goruntusu.
  * `/cmd_vel` ve `/nav/status`: Hiz komutu ve terminal durum metni.
* Satir 90-92: `timer_control_`: Her 50 ms'de bir (20 Hz) `control_loop()` dongusunu tetikler.

---

### 3. Parametrelerin Yuklenmesi: init_parameters() (Satir 107 - 171)
* Satir 120-124: PWM gaz sinirlari (`cruise_pwm`, `min_pwm`, `avoid_pwm`, `reverse_pwm`).
* Satir 130-132: Engel algilama mesafeleri: `obstacle_stop_dist = 3.00m` (DUR adiminin tetiklenecegi kesin mesafe).
* Satir 146-152: GUIDED mod hizlari: Seyir hizi 1.5 m/s, viraj taban hizi 0.6 m/s, yerinde donus hizi `pivot_rate = 1.0 rad/s`.
* Satir 155-159: Kamera beyaz serit renk esikleri (`white_val_min = 170`, `white_sat_max = 60`).

---

### 4. Otopilot Baglantisi: ensure_mavlink_ready() (Satir 173 - 202)
* Satir 176-183: ArduPilot ile UDP 14551 portu uzerinden soket acilir ve HEARTBEAT paketi beklenir.
* Satir 184-196: Baglanti kuruldugunda ArduPilot parametreleri otomatik yapilandirilir:
  * `WP_SPEED = 1.6`: GUIDED moddaki hedef seyir hizi.
  * `ATC_DECEL_MAX = 6.0`: Engele 3 metre kala aninda durabilmesi icin yuksek frenleme ivmesi.
  * `ATC_STR_RAT_FF = 0.55` & `ATC_STR_RAT_P = 0.60`: Yerinde donuste diferansiyel tork kazanclari.
* Satir 198-201: Guvenlik kilidi: Kod araci zorla ARM etmez; kullanici MAVProxy ekranina `mode guided` yazana kadar sistem beklemede kalir.

---

### 5. Sensor Geri Cagri Fonksiyonlari (Callbacks)

#### A. Odometri: odom_callback (Satir 204 - 215)
* `/odometry` mesaji gelir.
* x, y konumlari, anlik bileske hiz `current_speed_` ve quaternion yoneliminden radyan cinsinden arac pusula acisi (`current_yaw_`) cikarilir.

#### B. LiDAR: scan_callback (Satir 217 - 245)
* `/scan` lazer isinlari ($r, \theta$) taranir; $x = r \cdot \cos(\theta)$, $y = r \cdot \sin(\theta)$ formuluyle kartezyen metreye donusturulur.
* Satir 228: `in_robot`: Aracin kendi tekerlek veya sasisine carpan yansimalar elenir ($|x| \le 0.45\text{m}$, $|y| \le 0.32\text{m}$).
* Kalan temiz engeller `lidar_pts_` dizisine ve Hector SLAM haritasina aktarilir.

#### C. ZED Kamera: image_callback (Satir 247 - 318)
* Satir 263: `extractor_.extract(frame, cam_model_)`: Goruntu HSV uzayina alinir, beyaz ve sari cizgiler bulunur; IPM (kus bakisi donusum) ile piksel koordinatlari base_link metre koordinatina dokulur (`obs.line_pts`).
* Satir 279-280: Bulunan cizgiler `WorldGrid` kalici hafizasina kaydedilir. Boylece arac viraj alirken cizgiler kameranin acisindan ciksa bile nerede serit oldugunu hafizasindan hatirlar.
* Satir 294-316: Serit maskesi yesil renkle boyanip `/perception/lane_debug` goruntusu olarak yayinlanir.

---

### 6. Geometrik Koridor Referansi: get_corridor_ref() (Satir 326 - 384)
* Aracin bulundugu $(x, y)$ koordinatina gore parkurun neresinde oldugu (Guney, Bati, Kuzey, Dogu duzlugu veya virajlar) tespit edilir.
* Yolun orta cizgisine gore yanal sapma (`cross_track_err`) ve takip edilmesi gereken teget pusula acisi (`target_yaw`) hesaplanir. Bu sayede arac engeli astiktan sonra savrulmadan dogrudan yolun ortasina geri doner.

---

### 7. Ana Karar ve Kontrol Dongusu: control_loop() (Satir 386 - 650)
Her 50 ms'de bir (20 Hz) calisan ana algoritma:

1. Birlesik Maliyet Haritasi (Costmap) Insasi (Satir 412-448):
   * `costmap_->clear()`: Onceki dongunun haritasi temizlenir.
   * LiDAR engelleri haritaya deger 100 (duvar) olarak yazilir.
   * Kameradan gelen anlik seritler ve hafizadaki eski cizgiler haritaya deger 100 olarak yazilir.
   * `costmap_->inflate(0.35f)`: Aracin genisligi hesaba katilarak tum cizgilerin ve dubalarin etrafina 35 cm guvenlik tamponu sisirilir (RViz'deki mor alan).
   * Harita `/costmap/local_grid` olarak yayinlanir.

2. On Koridor Engel Analizi (Satir 461-484):
   * LiDAR noktalari taranir. Aracin gidis genisliginde ($|y| \le 0.78\text{m}$) en yakindaki engelin mesafesi (`min_obs_fwd`) ve dar burun koridorundaki engel mesafesi (`min_obs_nose`) olculur.

3. Trajectory Rollout / DWA Yol Planlayici (Satir 487-509):
   * `planner_->plan(...)` cagrilir.
   * 41 farkli yay egriligi ($k \in [-1.6, +1.6]$) denenir; sisirilmis engellere ve serit cizgilerine carpmayan en acik rota secilir (`plan.k`).
   * Secilen rota `/planned_path` (yesil cizgi) olarak yayinlanir.

4. GUIDED Mod Guvenlik Kilidi (Satir 516-557):
   * MAVLink'ten aracin modu sorgulanir. Arac GUIDED degilse hicbir hareket komutu uretilmez, motorlara sifir verilir.
   * Arac GUIDED moda alindiginda otomatik `mav_.arm(true)` cagrilarak motor kilitleri acilir.

5. 3 Adimli Kesin Durum Makinesi (Satir 560-602):
   * Durum 0: DEVAM ET: On koridorda engel <= 3.0m olursa hemen Durum 1 (DUR)'a gecer.
   * Durum 1: DUR: Ileri hiz sifirlanir, kaymayi onlemek icin aktif ters tork verilir ($v = -0.4\text{ m/s}$, $w = 0$). Arac tamamen durup 0.5 sn bekleyince Durum 2 (DON)'e gecer. Engelin seritteki konumuna gore donecegi yon kilitlenir (`rec_dir_`: serit icine dogru +1 Sol, -1 Sag).
   * Durum 2: DON: Arac oldugu yerde doner ($v = 0$, $w = \pm 1.0\text{ rad/s}$). Aracin burnu engelden kurtulana ve yaklasik 25-30 derece donene kadar doner; yol acilinca Durum 0 (DEVAM ET)'e geri doner.

6. Motor Komutunun Uretilmesi ve Gonderilmesi (Satir 622-650):
   * Engele yaklastikca hiz kademeli yavaslatilir, virajlarda savrulmamak icin hiz kirpilir.
   * Acisal hiz $w = k \cdot v$ formuluyle direksiyon acisina cevrilir.
   * Satir 641-642: `mav_.send_guided_cmd(thrust, -w_cmd)` ile ArduPilot'a UDP 14551'den iletilir ve fiziksel tekerlekler doner.
   * Ayni komut `/cmd_vel` konusuna da basilir.

---

## BAGLI TUM ALT MODULLER VE DOSYA YOLLARI

| Modul | Dosya Yolu | Gorevi ve Sorumlulugu |
| :--- | :--- | :--- |
| **Kamera & Serit Algisi** | [lane_perception.hpp](algo/src/mtc_ugv_perception/include/mtc_ugv_perception/lane_perception.hpp) | Pinhole kamera modeli, piksel-metre IPM donusumu, HSV sari/beyaz filtreleme ve WorldGrid kalici serit hafizasi. |
| **Yerel Maliyet Haritasi** | [costmap.hpp](algo/src/mtc_ugv_navigation/include/mtc_ugv_navigation/costmap.hpp) | 16m x 16m izgara harita, LiDAR ve kamera noktalarini birlestirme, 35 cm guvenlik sisirmesi (inflate). |
| **Yay Yol Planlayici** | [local_planner.hpp](algo/src/mtc_ugv_navigation/include/mtc_ugv_navigation/local_planner.hpp) | 41 farkli yay egriligini simule eden Trajectory Rollout algoritmasi; en dusuk maliyetli guvenli rotayi secer. |
| **MAVLink Surucusu** | [mavlink_driver.cpp](algo/src/mtc_ugv_control/src/mavlink_driver.cpp) <br> [mavlink_driver.hpp](algo/src/mtc_ugv_control/include/mtc_ugv_control/mavlink_driver.hpp) | Linux UDP soketi uzerinden ArduPilot ile 127.0.0.1:14551 portunda haberlesir; SET_ATTITUDE_TARGET komutlarini iletir. |
| **Hector SLAM Haritasi** | [slam_map.hpp](algo/src/mtc_ugv_navigation/include/mtc_ugv_navigation/slam_map.hpp) | LiDAR isinlari ve odometriyi birlestirerek kalici 80m x 80m /map haritasini uretir. |
| **Arac Ayarlari (YAML)** | [arac_ayarlari.yaml](algo/config/arac_ayarlari.yaml) | Seyir hizi, durma mesafesi (3.0m), yerinde donus hizi ve kamera esiklerinin kod derlemeden degistirildigi yapilandirma dosyasi. |
| **Gazebo-ROS Koprusu** | [bridge.yaml](sim/rover_sim/config/bridge.yaml) | Gazebo kamera, lidar ve odometri verilerini ROS 2 konularina baglayan kopru kurallari. |
| **SITL Baslatici** | [sitl.launch.py](sim/rover_sim/launch/sitl.launch.py) | ArduPilot Rover ve micro-ROS DDS ajanini arka planda ayaga kaldiran ROS 2 launch dosyasi. |
| **Yarisma Parkuru (SDF)** | [aracparkur1.sdf](sim/rover_sim/worlds/aracparkur1.sdf) | 6 metre genisliginde seritlere ve kare prizma (0.5m x 0.5m x 1.2m) engellere sahip Gazebo dunyasi. |
| **Arac Modeli (SDF)** | [model_with_sensors_1.5x.sdf](sim/rover_sim/models/wildthumper/model_with_sensors_1.5x.sdf) | ZED kamera, 2D LiDAR ve 6 tekerlek suspansiyon fizigini barindiran rover robot modeli. |

---

## SCRIPT SCRIPT VERI AKISI VE BAGLANTI TABLOSU

```mermaid
flowchart LR
    subgraph S1 [1. Terminal: ./sitl.sh]
        AP["ArduPilot SITL"]
        MP["MAVProxy Konsol & Harita"]
    end

    subgraph S2 [2. Terminal: ./gazebo.sh]
        GZ["Gazebo Fizik Simulatoru"]
        BR["ros_gz_bridge"]
    end

    subgraph S4 [4. Terminal: ./baslat.sh]
        LF["lane_follower_node"]
    end

    subgraph S3 [3. Terminal: ./rviz.sh]
        RV["RViz2 3D Gorsellestirme"]
    end

    GZ -- UDP 5501 (Sensor/Fizik) --> AP
    AP -- UDP 5501 (Motor PWM/Tork) --> GZ
    AP -- UDP 14550 --> MP

    GZ --> BR
    BR -- "/camera/image_raw" --> LF
    BR -- "/scan" --> LF
    BR -- "/odometry" --> LF

    LF -- UDP 14551 (MAVLink Komutlari) --> AP
    AP -- UDP 14551 (Mod & Telemetri) --> LF

    BR -- "/camera, /scan, /odometry" --> RV
    LF -- "/planned_path (Yesil Yol)" --> RV
    LF -- "/costmap/local_grid (Mor Engel)" --> RV
    LF -- "/map (SLAM Haritasi)" --> RV
```

### Scriptlerin Giris / Cikis Matrisi

1. **`./sitl.sh`:**
   * **Giris:** Gazebo'dan simulasyon fizigi (`UDP 5501`), `baslat.sh`'tan otonom hareket komutu (`UDP 14551`), kullanicidan `mode guided`.
   * **Cikis:** Gazebo'ya motor PWM degerleri (`UDP 5501`), MAVProxy ekranina canli harita ve telemetri.
2. **`./gazebo.sh`:**
   * **Giris:** ArduPilot'tan motor torklari (`UDP 5501`).
   * **Cikis:** ROS 2 dunyasina `/camera/image_raw`, `/scan`, `/odometry`.
3. **`./baslat.sh`:**
   * **Giris:** Gazebo'dan kamera, lidar, odometri; ArduPilot'tan GUIDED mod durumu (`UDP 14551`).
   * **Cikis:** ArduPilot'a surus komutu (`mav_.send_guided_cmd`, `UDP 14551`); RViz'e `/planned_path`, `/costmap/local_grid`, `/map`.
4. **`./rviz.sh`:**
   * **Giris:** `/camera/image_raw`, `/scan`, `/planned_path`, `/costmap/local_grid`, `/map`.
   * **Cikis:** Yok (Sadece monitore 3D goruntu cizer).

---

## Temel ROS 2 Konulari (Topics)

| Konu (Topic) | Mesaj Tipi | Aciklama |
| :--- | :--- | :--- |
| `/planned_path` | `nav_msgs/msg/Path` | Planlanan otonom yesil surus rotasi |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | ZED kamera ham renkli goruntu |
| `/perception/lane_debug` | `sensor_msgs/msg/Image` | Serit maskesi ve merkez cizgisi debug goruntusu |
| `/scan` | `sensor_msgs/msg/LaserScan` | 2D LiDAR engel tarama verisi |
| `/odometry` | `nav_msgs/msg/Odometry` | Aracin anlik konum (X, Y) ve yonelim (Yaw) bilgisi |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Hector SLAM tabanli kalici izgara haritasi |
| `/costmap/local_grid` | `nav_msgs/msg/OccupancyGrid` | Birlesik yerel maliyet haritasi |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Dogrusal hiz ve acisal donus komutlari |
| `/nav/status` | `std_msgs/msg/String` | Anlik surus, mod ve engel durumu |

---

## Lisans
Bu proje [MIT Lisansi](LICENSE) kapsaminda lisanslanmistir.
