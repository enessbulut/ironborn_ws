# IronBorn İDA — Sistem Geliştirme Kılavuzu

> **Takım:** IronBorn_DGM  
> **Yarışma:** TEKNOFEST 2026 İnsansız Deniz Aracı  
> **Sistem:** Ubuntu 22.04 · ROS2 Humble · Gazebo Garden  
> **Araç:** Katamaran USV (çift ponton, diferansiyel tahrik)

---

## İÇİNDEKİLER

1. [Sistem Mimarisi](#1-sistem-mimarisi)
2. [Workspace Yapısı](#2-workspace-yapısı)
3. [Mevcut Dosyalar ve Durumları](#3-mevcut-dosyalar-ve-durumları)
4. [Topic Mimarisi](#4-topic-mimarisi)
5. [Simülasyon Altyapısı](#5-simülasyon-altyapısı)
6. [Algılama Katmanı](#6-algılama-katmanı)
7. [Otonom Kontrol Katmanı](#7-otonom-kontrol-katmanı)
8. [Şartname Zorunlu Bileşenler](#8-şartname-zorunlu-bileşenler)
9. [Eksik Bileşenler ve Öncelik Sırası](#9-eksik-bileşenler-ve-öncelik-sırası)
10. [Derleme ve Çalıştırma](#10-derleme-ve-çalıştırma)
11. [Test Prosedürleri](#11-test-prosedürleri)
12. [Şartname Kontrol Listesi](#12-şartname-kontrol-listesi)

---

## 1. Sistem Mimarisi

### 1.1 Genel Bakış

```
┌─────────────────────────────────────────────────────────┐
│                    GAZEBO GARDEN                         │
│  parkur.sdf  +  ironborn_usv/model.sdf                  │
│  dubalar (turuncu/sarı/hedef) + su ortamı               │
└──────────────────────┬──────────────────────────────────┘
                       │ ros_gz_bridge
┌──────────────────────▼──────────────────────────────────┐
│                 ALGI KATMANI                             │
│  lidar_okuyucu → duba_tespiti → iha_renk → hedef_angajman│
└──────────────────────┬──────────────────────────────────┘
                       │ ROS2 Topics
┌──────────────────────▼──────────────────────────────────┐
│              OTONOM KONTROL KATMANI                      │
│  gorev_yoneticisi → pid_kontrolcu → waypoint_navigasyon  │
│  guvenli_durdurma (her zaman aktif)                     │
└──────────────────────┬──────────────────────────────────┘
                       │ /cmd_vel (Twist)
┌──────────────────────▼──────────────────────────────────┐
│                  İDA THRUSTER                            │
│  sol thruster + sağ thruster (diferansiyel)             │
└─────────────────────────────────────────────────────────┘
```

### 1.2 Parkur Akışı (Şartname Bölüm 5.5.2)

```
[BAŞLANGIÇ x=0]
      │
      ▼
[PARKUR-1: x=10→40]  Slalom — GN1→GN2→GN3→GN4 zigzag
  Kenar dubalar: turuncu (y=±4m)
  Tamamlama: en az 5 GN geçişi (şartname madde 5.5.2.3)
      │
      ▼
[GEÇİŞ: x=40→50]
      │
      ▼
[PARKUR-2: x=50→85]  Engel — sarı dubalardan kaçın
  Kenar dubalar: turuncu (y=±5m)
  Engel dubalar: sarı (koridor içi)
  Tamamlama: GN5'e (x=85) ulaş (şartname madde 5.5.2.4)
      │
      ▼
[GEÇİŞ: x=85→95]  İHA plakayı okur, renk kilitlenir
      │
      ▼
[PARKUR-3: x=95→110]  Kamikaze — hedefe temas
  Hedef dubalar: kırmızı(y=+4) / yeşil(y=0) / siyah(y=-4)
  Tamamlama: fiziksel temas (şartname madde 5.5.2.5)
      │
      ▼
[BİTİŞ] Manuel karaya dönüş
```

### 1.3 Araç Teknik Özellikleri

| Özellik | Değer | Şartname |
|---------|-------|----------|
| Tip | Katamaran (çift ponton) | — |
| Boyut | 100×80×40 cm | Max 150×200×200 cm ✅ |
| Gövde min | 100×80×40 cm | Min 75×75×30 cm ✅ |
| Ağırlık | ~20 kg | < 50 kg ✅ |
| Tahrik | 2× BLDC su altı motoru | Yanmalı yok ✅ |
| Enerji | LiPo batarya | Batarya ✅ |
| Deniz durumu | Durum-2'ye kadar | ✅ |

---

## 2. Workspace Yapısı

```
~/ironborn_ws/
├── src/
│   ├── ironborn_vision/
│   │   ├── ironborn_vision/
│   │   │   ├── __init__.py
│   │   │   ├── duba_tespiti.py           [YAZILACAK]
│   │   │   ├── iha_renk_tespiti.py       [YAZILACAK - ROS2 versiyonu]
│   │   │   ├── hedef_angajman.py         [YAZILACAK]
│   │   │   ├── goruntu_utils.py          [YAZILACAK - ortak modül]
│   │   │   ├── gorev_yoneticisi.py       [YAZILACAK]
│   │   │   ├── pid_kontrolcu.py          [YAZILACAK]
│   │   │   ├── waypoint_navigasyon.py    [YAZILACAK]
│   │   │   ├── guvenli_durdurma.py       [YAZILACAK]
│   │   │   ├── telemetri_kaydedici.py    [YAZILACAK]
│   │   │   └── otonomi_video.py          [YAZILACAK - zorunlu]
│   │   ├── launch/
│   │   │   └── tam_sistem.launch.py      [YAZILACAK]
│   │   ├── config/
│   │   │   ├── duba_config.yaml
│   │   │   ├── iha_config.yaml
│   │   │   └── kamera_config.yaml
│   │   ├── package.xml
│   │   ├── setup.py
│   │   └── setup.cfg
│   │
│   └── ironborn_lidar/
│       ├── ironborn_lidar/
│       │   ├── __init__.py
│       │   └── lidar_okuyucu.py          [✅ MEVCUT - gelişmiş versiyon yazılacak]
│       ├── launch/lidar_launch.py
│       ├── config/lidar_config.yaml
│       ├── package.xml
│       ├── setup.py
│       └── setup.cfg
│
├── models/
│   └── ironborn_usv/
│       ├── model.config
│       └── model.sdf                     [YAZILACAK]
│
├── recordings/   ← Kamera mp4 (Şartname Dosya 1)
├── data/         ← Telemetri CSV (Şartname Dosya 2)
└── logs/

~/ida_sim/        ← Simülasyon (MEVCUT ve TAMAM)
├── worlds/parkur.sdf                     [✅ TAMAM]
└── launch/parkur_launch.py               [✅ VAR - bridge topic'leri güncellenmeli]
```

### 2.1 Kurulum Komutları

```bash
mkdir -p ~/ironborn_ws/src/ironborn_vision/ironborn_vision
mkdir -p ~/ironborn_ws/src/ironborn_vision/launch
mkdir -p ~/ironborn_ws/src/ironborn_vision/config
mkdir -p ~/ironborn_ws/src/ironborn_lidar/ironborn_lidar
mkdir -p ~/ironborn_ws/src/ironborn_lidar/launch
mkdir -p ~/ironborn_ws/src/ironborn_lidar/config
mkdir -p ~/ironborn_ws/models/ironborn_usv
mkdir -p ~/ironborn_ws/recordings
mkdir -p ~/ironborn_ws/data
mkdir -p ~/ironborn_ws/logs

pip install opencv-python numpy scikit-learn pyyaml --break-system-packages
sudo apt install -y ros-humble-cv-bridge ros-humble-image-transport \
  ros-humble-ros-gz-bridge ros-humble-ros-gz-sim ros-humble-ros-gz-image

cd ~/ironborn_ws
colcon build --symlink-install
source install/setup.bash
echo "source ~/ironborn_ws/install/setup.bash" >> ~/.bashrc
echo "export GZ_SIM_RESOURCE_PATH=\$GZ_SIM_RESOURCE_PATH:\$HOME/ironborn_ws/models" >> ~/.bashrc
```

---

## 3. Mevcut Dosyalar ve Durumları

### 3.1 ✅ Tamamlanan

#### `lidar_okuyucu.py` (211 satır) — ROS2 Node
**Sınıf:** `LidarOkuyucu(Node)`

**Publisher'lar:**
```
/ida/lidar/ozet      String JSON   — engel özeti
/ida/lidar/vektor    Float32[]     — [mesafe, aci, yon]
/ida/lidar/marker_v2 Marker        — RViz görselleştirme
```

**Özellikler:**
- NumPy vektörize işlemler (hızlı)
- 4 sektör analizi: İLERİ / SAĞ / SOL / ARKA
- Tehlike (1.5m) ve uyarı (3.0m) eşikleri
- Throttle ile akıllı loglama

**⚠️ Bilinen Sorunlar:**
- `scan_topic` varsayılanı `/scan` → `/ironborn/lidar/scan` olmalı
- Su yüzeyi gürültü filtresi yok
- Duba kümeleme ve boyut tahmini yok
- Şartname Dosya 3 (cost map) kaydı yok

---

#### `iha_renk_tespiti.py` (525 satır) — Standalone
**Sınıflar:** `LoggerSetup`, `ColorDetector`, `PlateDetector`, `DataLogger`, `UDPCommunicator`

**Özellikler:**
- K-means (k=3) + HSV filtre
- CLAHE kontrast iyileştirme
- Video kayıt (Şartname Dosya 1 kısmen)
- UDP çıkış (127.0.0.1:5005)
- Temporal smoothing (deque)
- Config YAML desteği

**⚠️ Bilinen Sorunlar:**
- ROS2 Node değil — simülasyon kamerasına bağlanamaz
- `/ironborn/iha/kilitli` topic'i yok
- Simülasyon/gerçek HSV ayrımı yok

---

#### `ida_renk_tespiti.py` (603 satır) — Standalone
**Sınıflar:** `ColorRange`, `RangeManager`, `Config`, `ColorDetector`, `CameraManager`, `Detection`, `ColorTracker`, `CLI`

**Özellikler:**
- Quantize bin tabanlı HSV aralığı
- CLAHE iyileştirme
- Optical tracker (kayıp takip)
- Dynamic tolerance

**⚠️ Bilinen Sorunlar:**
- ROS2 Node değil
- Hedef angajman mantığı yok
- Yön hatası ve mesafe yayını yok

---

#### `parkur.sdf` — Gazebo Dünyası ✅ TAMAM
**İçerik:**
- 31 model: dubalar + güvenlik + kıyı plakası
- Parkur-1: 12 turuncu kenar duba (slalom, y=±4m)
- Parkur-2: 10 turuncu kenar + 6 sarı engel duba
- Parkur-3: 3 hedef duba (kırmızı y=+4 / yeşil y=0 / siyah y=-4)
- 16 beyaz güvenlik sosis duba
- GN marker'ları gn1-gn5

**Duba Özellikleri:**
```
Kenar duba:  RAL 2003 turuncu, çap=0.30m, z=-0.10
Engel duba:  RAL 1026 sarı,    çap=0.30m, z=-0.10
Hedef duba:  renkli,           çap=0.50m, z=-0.20
```

---

### 3.2 🔶 Prompt Yazıldı — Kod Bekleniyor

| Dosya | Amaç |
|-------|------|
| `duba_tespiti.py` | Turuncu/sarı duba → ROS2 topic |
| `iha_renk_tespiti.py` (ROS2) | Plaka tespiti + kilitleme |
| `hedef_angajman.py` | Parkur-3 yön hatası + mesafe |
| `lidar_okuyucu.py` (gelişmiş) | Kümeleme, cost map, kaçınma yönü |
| `gorev_yoneticisi.py` | State machine |
| `pid_kontrolcu.py` | Heading + hız PID → cmd_vel |
| `waypoint_navigasyon.py` | GPS takip + engel kaçınma |
| `guvenli_durdurma.py` | Acil durdurma (şartname) |
| `tam_sistem.launch.py` | Tüm sistemi başlat |

---

### 3.3 ❌ Hiç Yazılmadı

| Dosya | Amaç | Öncelik |
|-------|------|---------|
| `ironborn_usv/model.sdf` | Gazebo araç modeli | 🔴 Kritik |
| `telemetri_kaydedici.py` | Şartname Dosya 2 CSV | 🔴 Zorunlu |
| `otonomi_video.py` | Bölüm 3.3 finale kalmak | 🔴 Zorunlu |
| Yeniden başlama mantığı | Şartname 5.5.3.1 | 🟡 Önemli |
| TS3 sayacı | Puan kaybı önleme | 🟡 Önemli |

---

## 4. Topic Mimarisi (38 topic)

### 4.1 Gazebo → ROS2

```
/ironborn/camera/image_raw      Image       30fps 1280×720
/ironborn/camera2/image_raw     Image       15fps 640×480
/ironborn/imu                   Imu         100Hz
/ironborn/navsat                NavSatFix   10Hz
/ironborn/lidar/scan            LaserScan   270° 720pt 25m
/model/ironborn/odometry        Odometry    50Hz
/clock                          Clock
```

### 4.2 ROS2 → Gazebo

```
/cmd_vel                        Twist       linear.x + angular.z
/ironborn/left_thrust           Double      sol thruster N
/ironborn/right_thrust          Double      sağ thruster N
```

### 4.3 LiDAR Node

```
/ironborn/lidar/ozet            String      JSON engel özeti
/ironborn/lidar/vektor          Float32[]   [mesafe, aci, yon]
/ironborn/lidar/engeller        String      JSON küme listesi
/ironborn/lidar/kacınma_yon     Float32     -1.0 sol / +1.0 sağ
/ironborn/lidar/cost_map        String      JSON ızgara
/ironborn/lidar/durum           String      TEMIZ/UYARI/TEHLIKE/KRITIK
/ironborn/lidar/koridor_merkez  Float32     merkez kayma hatası
/ironborn/lidar/hedef_mesafe    Float32     P3 hedef mesafesi
```

### 4.4 Görüntü İşleme Node'ları

```
/ironborn/duba/turuncu_sol      String      JSON sol kenar dubalar
/ironborn/duba/turuncu_sag      String      JSON sağ kenar dubalar
/ironborn/duba/sari_engel       String      JSON engel dubalar
/ironborn/iha/tespit_renk       String      red/green/black/unknown
/ironborn/iha/kilitli           Bool        angajmana hazır
/ironborn/iha/guven             Float32     0.0-1.0
/ironborn/hedef/tespit          String      JSON hedef duba
/ironborn/hedef/yon_hatasi      Float32     -1.0 sol / +1.0 sağ
/ironborn/hedef/mesafe          Float32     tahmini metre
/ironborn/hedef/angajman_hazir  Bool        düz git
```

### 4.5 Kontrol Node'ları

```
/ironborn/gorev/durum           String      state machine durumu
/ironborn/gorev/hedef_nokta     Point       aktif waypoint x,y
/ironborn/gorev/mod             String      SLALOM/ENGEL_KACIN/ANGAJMAN/DUR
/ironborn/nav/mevcut_konum      Point       yerel x,y
/ironborn/nav/hedefe_mesafe     Float32     hedefe uzaklık metre
/ironborn/nav/kacınma_vektoru   Float32     engel kaçınma yönü
/ironborn/nav/parkur_gecis      String      P1_BITTI/P2_BITTI
/ironborn/nav/gecis_sayisi      Int32       GN geçiş sayacı
/ironborn/pid/hata_heading      Float32     heading hatası derece
/ironborn/pid/durum             String      JSON PID durumu
/ironborn/guvenlik/motor_kes    Bool        motorları kes
/ironborn/guvenlik/durum        String      NORMAL/DURDURULDU
```

### 4.6 Servisler

```
/ironborn/gorev/baslat          Trigger     görevi başlat
/ironborn/gorev/acil_dur        Trigger     acil durdur
/ironborn/gorev/nokta_yukle     SetBool     4 nokta JSON
/ironborn/iha/kilidi_sifirla    Trigger     İHA kilidi sıfırla
/ironborn/guvenlik/acil_dur     Trigger     manuel acil dur
/ironborn/guvenlik/sifirla      Trigger     güvenlik sıfırla
```

---

## 5. Simülasyon Altyapısı

### 5.1 Bridge Topic Düzeltmesi

`parkur_launch.py` içindeki bridge argümanlarını güncelle:

```python
# YANLIŞ (wamv kalıntıları):
'/model/wamv/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
'/navsat/fix@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat',
'/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
'/lidar/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',

# DOĞRU (ironborn):
'/model/ironborn/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
'/ironborn/navsat@sensor_msgs/msg/NavSatFix[gz.msgs.NavSat',
'/ironborn/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
'/ironborn/lidar/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
```

Kameralar için ayrı image_bridge:
```python
image_bridge = Node(
    package='ros_gz_image',
    executable='image_bridge',
    arguments=[
        '/ironborn/camera/image_raw',
        '/ironborn/camera2/image_raw',
    ]
)
```

### 5.2 İDA Model Özellikleri (model.sdf)

```
GÖVDE:
  Sol ponton:    1.00×0.18×0.25m  y=+0.31
  Sağ ponton:    1.00×0.18×0.25m  y=-0.31
  Köprü:         0.90×0.10×0.08m  z=+0.15
  Elektronik:    0.45×0.35×0.15m  z=+0.23

THRUSTER:
  Sol: x=-0.45 y=+0.31 z=-0.10  max=35N
  Sağ: x=-0.45 y=-0.31 z=-0.10  max=35N
  DiffDrive: wheel_separation=0.62m

SENSÖRLER:
  Kamera1: x=+0.43 z=+0.20  1280×720 30fps FOV=1.2rad
  Kamera2: x=+0.30 z=+0.25  640×480 15fps pitch=-0.5rad
  IMU:     merkez  100Hz
  GPS:     x=-0.20 z=+0.28  10Hz
  Lidar:   x=+0.35 z=+0.22  270° 720pt 25m

HİDRODİNAMİK: Xuu=-12.0  Yvv=-40.0  Nrr=-8.0

ŞARTNAME GÖRSELLERİ:
  Kırmızı buton:  x=-0.10 z=+0.23  (güç kesme)
  Çeki demiri:    x=-0.46 z=+0.15
  "IronBorn" isim bandı: iskele + sancak + kıç
```

---

## 6. Algılama Katmanı

### 6.1 Duba Tespiti

**HSV Renk Aralıkları:**
```python
TURUNCU_SIM  = {"lower": [10, 180, 120], "upper": [18, 255, 255]}  # RAL 2003
TURUNCU_REAL = {"lower": [8,  150, 100], "upper": [20, 255, 255]}
SARI_SIM     = {"lower": [25, 200, 150], "upper": [30, 255, 255]}  # RAL 1026
SARI_REAL    = {"lower": [22, 150, 100], "upper": [32, 255, 255]}
```

**Deniz Ortamı Pipeline:**
```
frame → CLAHE (LAB-L) → Su maskesi (H=85-130) 
      → Morfoloji → Renk maskesi → Kontur → Bbox + mesafe
```

**Mesafe Tahmini:**
```python
mesafe = focal_length * 0.30 / piksel_genislik
# 0.30m = şartname duba çapı, focal_length = 500px
```

---

### 6.2 İHA Renk Tespiti

**Kilitleme (Şartname 5.5.2.5):**
```python
BUFFER_SIZE    = 15    # son kaç frame bakılacak
LOCK_THRESHOLD = 0.80  # %80 aynı renk → kilitle

# Kilitlenince /ironborn/iha/kilitli = True
# İDA harekete başlamadan önce çağrılmalı
```

**Plaka Renk Aralıkları:**
```python
PLAKA = {
    "red":   {"sim":([0,150,100],[10,255,255]),  "real":([0,120,70],[10,255,255])},
    "green": {"sim":([50,150,100],[80,255,255]), "real":([36,80,40],[86,255,255])},
    "black": {"sim":([0,0,0],[180,60,60]),        "real":([0,0,0],[180,255,50])},
}
```

---

### 6.3 Hedef Angajman — TS3 Kuralı

```
TS3=0 → 100 puan  (yanlış hedefe hiç dokunmadan)
TS3=1 → 50 puan
TS3=2 → 5 puan
TS3>8 → 1 puan
```

**Angajman Hazır Koşulları:**
```python
angajman_hazir = (
    iha_kilitli == True         # İHA rengi kilitledi
    and hedef_tespit == True    # Görüntüde var
    and abs(yon_hatasi) < 0.15  # Ortalanmış
    and mesafe < 5.0            # Yakın
)
```

---

### 6.4 LiDAR Gelişmiş

**Duba Kümeleme:**
```python
KUME_ESIGI = 0.30  # metre

# Nesne tipi:
# gerçek_gen < 0.15m  → gürültü (sil)
# 0.15-0.40m          → KENAR_DUBA (çap 30cm)
# 0.40-0.65m          → HEDEF_DUBA (çap 50cm)
# > 0.65m             → BÜYÜK_ENGEL
```

**Gürültü Filtresi:**
- Tek nokta filtresi (komşu farkı > %50)
- Temporal filtre (son 3 frame'de olmalı)
- Min küme boyutu: 2 nokta

---

## 7. Otonom Kontrol Katmanı

### 7.1 State Machine

```
DURUMLAR:
  BEKLE → BASLANGIC → PARKUR1 → P1P2_GECIS
  → PARKUR2 → P2P3_GECIS → PARKUR3
  → TAMAMLANDI / ACIL_DURDUR

GEÇİŞ KOŞULLARI:
  BEKLE      → BASLANGIC:   /gorev/baslat servisi
  BASLANGIC  → PARKUR1:     odom.x > 8.0m
  PARKUR1    → P1P2_GECIS:  odom.x > 42.0 AND gecis >= 5
  P1P2_GECIS → PARKUR2:     odom.x > 48.0
  PARKUR2    → P2P3_GECIS:  odom.x > 87.0 AND hedef_ulasildi
  P2P3_GECIS → PARKUR3:     iha_kilitli AND odom.x > 95.0
  PARKUR3    → TAMAMLANDI:  angajman_hazir AND mesafe < 0.3m
  HERHANGİ  → ACIL_DURDUR: lidar_durum = "KRITIK"
```

**Parkur-1 Waypoint'ler:**
```
GN1: (15, +2.5)  GN2: (22, -2.5)
GN3: (29, +2.5)  GN4: (36, -2.5)
GN5: (85,  0.0)  — Parkur-2 bitiş
```

**⚠️ Şartname Zorunlu Eklemeler:**
```python
self.yeniden_baslama_hakki = 1   # şartname 5.5.3.1
self.pas_gecme_hakki = 1         # -10 ceza puanı
self.ts3_sayaci = 0              # puan kaybı takibi
```

---

### 7.2 PID Parametreleri

```python
# HEADING PID
Kp_h = 2.0, Ki_h = 0.01, Kd_h = 0.5
anti_windup = 0.3
max_angular = 1.5  # rad/s

# HIZ PID
Kp_v = 1.5, Ki_v = 0.05, Kd_v = 0.2
hiz_profili = {">5m": 1.5, "1-5m": 0.8, "<1m": 0.3}  # m/s
```

**Mod Bazlı Davranış:**
```
SLALOM:      heading_pid, max_hiz=1.5
ENGEL_KACIN: angular.z += lidar × 0.8, max_hiz=1.0
ANGAJMAN:    angular.z += goruntu × 1.2, max_hiz=0.5
DUR:         linear.x=0, angular.z=0
```

**GPS → Yerel Koordinat:**
```python
dx = (lon - lon0) * cos(lat0) * 111320
dy = (lat - lat0) * 111320
hedef_yaw = atan2(dy, dx)
```

---

### 7.3 Güvenli Durdurma (Şartname 4.2)

**Tetikleyiciler:**
```
1. lidar_durum = "KRITIK"      (< 0.5m engel)
2. gorev_durum = "ACIL_DURDUR"
3. acil_dur = True             (RC veya YKİ)
4. 3 sn cmd_vel yok            (iletişim kesildi)
5. linear.x > 3.0 m/s         (beklenmedik hız)
```

---

## 8. Şartname Zorunlu Bileşenler

### 8.1 Veri Kaydı (Madde 4.2) — Yarışma Sonrası USB ile Teslim

**Dosya 1 — Kamera mp4:**
```
Format:   mp4, min 1Hz (30fps kaydedilir)
İçerik:   bbox + zaman etiketi + sınıf bilgisi
Kayıt:    ~/ironborn_ws/recordings/ida_kamera_{timestamp}.mp4
Durum:    🟡 kısmen var
```

**Dosya 2 — Telemetri CSV:**
```
Header:   timestamp_epoch, timestamp_human, lat, lon,
          speed_ms, heading_deg, roll_deg, pitch_deg,
          speed_setpoint, heading_setpoint, gorev_durumu
Frekans:  min 1Hz
Kayıt:    ~/ironborn_ws/data/telemetri_{timestamp}.csv
Durum:    ❌ telemetri_kaydedici.py yazılmalı
```

**Dosya 3 — Cost Map:**
```
İçerik:   polar ızgara (0.5m × 5° hücre, 10m yarıçap)
Frekans:  min 1Hz
Durum:    🔶 lidar gelişmiş versiyonunda mevcut
```

**Teslim:** Karaya alımdan 20 dakika içinde USB flash bellek ile  
Gecikmede: her dosya için -5 ceza puanı

---

### 8.2 Otonomi Videosu (Bölüm 3.3) — Finale Kalmak İçin

```
Süre:         2-5 dakika, kesintisiz
Çözünürlük:   min 720p
Platform:     YouTube (Liste dışı)
Son teslim:   21.07.2026 17:00

Video 3 ekrana bölünecek:
  Ekran 1 (sol üst):  YKİ ekran görüntüsü
  Ekran 2 (sol alt):  Temel grafikler
    - Gerçek hız + hız setpoint
    - Gerçek heading + heading setpoint
    - Thruster kuvvet isteği
  Ekran 3 (sağ):      Dış kamera görüntüsü
```

**⚠️ ŞU AN YOK — `otonomi_video.py` yazılmalı:**
```python
# Basit implementasyon önerisi
ekran1 = yki_goruntu()          # 640×480
ekran2 = grafik_ciz(telemetri)  # 640×480
ekran3 = kamera_frame           # 640×480
birlesik = np.hstack([ekran1, ekran2, ekran3])  # 1920×480
writer.write(birlesik)
```

---

## 9. Eksik Bileşenler ve Öncelik Sırası

### 9.1 Gazebo Testine Kadar (Kritik)

```
1. ironborn_usv/model.sdf     — araç olmadan test imkânsız
2. tam_sistem.launch.py       — tüm node'ları başlatacak
3. gorev_yoneticisi.py        — parkurlar arası geçiş
4. pid_kontrolcu.py           — araç hareket etmiyor
5. waypoint_navigasyon.py     — GN noktaları takip edilmiyor
6. guvenli_durdurma.py        — şartname teknik kontrol şartı
```

### 9.2 Finale Başvuruya Kadar (Zorunlu)

```
7. otonomi_video.py           — 21 Temmuz son teslim
8. telemetri_kaydedici.py     — Dosya 2 teslim zorunlu
9. Yeniden başlama mantığı    — gorev_yoneticisi'ne ekle
10. TS3 sayacı                — puan kaybı önleme
```

### 9.3 Gerçek Saha Öncesi

```
11. PID parametre tuning      — simde Kp/Kd ayarla
12. HSV renk kalibrasyonu     — sahada trackbar ile
13. GPS offset kalibrasyonu   — ilk NavSatFix referans
```

---

## 10. Derleme ve Çalıştırma

### 10.1 Sistem Başlatma

```bash
# Tüm sistem
ros2 launch ironborn_vision tam_sistem.launch.py

# Parkur modu seçerek
ros2 launch ironborn_vision tam_sistem.launch.py parkur:=2

# Gerçek kamera
ros2 launch ironborn_vision tam_sistem.launch.py mode:=real display:=true
```

### 10.2 Görevi Başlatma

```bash
# Görevi başlat
ros2 service call /ironborn/gorev/baslat std_srvs/srv/Trigger

# Acil durdur
ros2 service call /ironborn/gorev/acil_dur std_srvs/srv/Trigger

# Güvenliği sıfırla
ros2 service call /ironborn/guvenlik/sifirla std_srvs/srv/Trigger
```

### 10.3 İzleme

```bash
# Görev durumu
ros2 topic echo /ironborn/gorev/durum

# Araç hareketi
ros2 topic echo /cmd_vel

# LiDAR
ros2 topic echo /ironborn/lidar/ozet

# İHA kilitleme
ros2 topic echo /ironborn/iha/kilitli

# Frekans kontrolü
ros2 topic hz /ironborn/navsat
ros2 topic hz /ironborn/lidar/scan

# Runtime PID ayarı
ros2 param set /pid_kontrolcu_node kp_heading 1.5
ros2 param set /pid_kontrolcu_node kp_hiz 1.0
```

---

## 11. Test Prosedürleri

### Aşama 1 — Temel Bağlantı

```bash
gz sim -r ~/ida_sim/worlds/parkur.sdf -v 2
ros2 topic list | grep ironborn   # topic'ler geldi mi?
gz model --list                   # ironborn görünüyor mu?
```

### Aşama 2 — Manuel Hareket

```bash
# Düz ileri
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 1.0}, angular: {z: 0.0}}" --rate 10

# Dur
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}" --once
```

### Aşama 3 — Algılama Testi

```bash
ros2 topic echo /ironborn/lidar/ozet --once
ros2 topic echo /ironborn/duba/turuncu_sol --once
ros2 topic echo /ironborn/iha/tespit_renk
```

### Aşama 4 — Otonom Görev

```bash
ros2 launch ironborn_vision tam_sistem.launch.py
ros2 service call /ironborn/gorev/baslat std_srvs/srv/Trigger
watch -n 0.5 "ros2 topic echo /ironborn/gorev/durum --once"
```

### Yaygın Hatalar

```
❌ "No module named 'ironborn_vision'"
   → colcon build + source install/setup.bash

❌ Topic bulunamıyor
   → Bridge argümanları doğru mu? gz topic -l

❌ Araç hareket etmiyor
   → ros2 topic hz /cmd_vel  (yayınlanıyor mu?)
   → DiffDrive joint isimleri doğru mu?

❌ GPS 0,0 geliyor
   → parkur.sdf'te <spherical_coordinates> var mı?

❌ cv_bridge hatası
   → sudo apt install ros-humble-cv-bridge
```

---

## 12. Şartname Kontrol Listesi

### Teknik Kontrol

- [ ] Boyut maks: 150×200×200 cm ✅
- [ ] Boyut min gövde: 75×75×30 cm ✅
- [ ] Ağırlık < 50 kg ✅
- [ ] Kırmızı fiziksel güç anahtarı ✅
- [ ] Uzaktan güç kesme 🔶
- [ ] Çeki demiri ≥1 adet ✅
- [ ] Takım ismi 3 yerde (iskele/sancak/kıç) ✅
- [ ] Motor pervane nozul koruması ✅
- [ ] Su geçirmez batarya bölmesi ✅
- [ ] 2.4GHz / 5GHz WiFi kapalı ⚙️ donanım (Şartname Madde 4.1)
- [ ] Hücresel bağlantı (4G/LTE) kullanılmıyor (Şartname Madde 4.1)
- [ ] Görüntü aktarımı yok — kamera feed YKİ'ye gitmiyor (Şartname Madde 4.1) ✅

### Yarışma Günü

- [ ] Yeniden başlama hakkı (1 kez — puanlar sıfırlanır) 🔶
- [ ] Pas geçme hakkı (1 kez — 10 ceza puanı) 🔶
- [ ] TS3 sayacı takibi 🔶
- [ ] Dosya 1: Kamera mp4 hazır 🟡
- [ ] Dosya 2: Telemetri CSV hazır ❌
- [ ] Dosya 3: Cost map CSV hazır 🔶
- [ ] Karaya alımdan 20 dk içinde USB teslim

### Puanlama Özeti

| Bileşen | Maks Puan |
|---------|-----------|
| Kritik Tasarım Raporu | 15 |
| Parkur-1 (başlama + geçişler) | 55 |
| Parkur-2 (kenar + engel) | 100 |
| Parkur-3 (angajman + İHA bonus) | 145 |
| **TOPLAM** | **315** |

**Önemli Ceza Puanları:**
```
Haberleşme ihlali (başka takım yarışırken modül açık): -150
Yasak frekans kullanımı:  -55
Görev/komut ihlali:       -50
Deniz kirliliği:          -20
Pas geçme:                -10
Her geç teslim dosyası:    -5
Teknik kontrol gecikmesi:  -5
```

---

## CLAUDE PRO KULLANIM NOTLARI

Bu dosyayı VS Code'daki Claude Pro'ya verirken şu şablonu kullan:

```
Bu dosya IronBorn İDA sisteminin tam teknik dokümantasyonudur.
Sistem: Ubuntu 22.04 · ROS2 Humble · Gazebo Garden
Takım: IronBorn_DGM · TEKNOFEST 2026

[Görev]: {buraya ne istediğini yaz}

Önemli kısıtlar:
- Tüm topic'ler /ironborn/ prefix'i ile başlar
- Araç katamaran, DiffDrive tahrik
- Simülasyon topic: /ironborn/lidar/scan (scan değil)
- Kameralar: camera/image_raw ve camera2/image_raw
- use_sim_time: true
```

**PID Tuning için:**
1. Önce Kp artır → araç hedefe gitsin
2. Titreme varsa Kd ekle
3. Kalıcı hata varsa Ki ekle
4. Değerleri kaydet: `ros2 param dump /pid_kontrolcu_node`

**Gerçek Sahada:**
- HSV `--calibrate` modunda mutlaka ayarla
- Güneş açısı simülasyondan çok farklı
- İlk NavSatFix mesajını GPS referans olarak kaydet
- 2.4GHz/5GHz WiFi kapalı olduğunu tekrar kontrol et

**Otonomi Videosu Hazırlık (Son Teslim: 21.07.2026 17:00):**
- En az 1 hafta öncesinden hazır ol
- YouTube'a yükle, linki KYS'ye gir
- 3 ekranın senkronize çalıştığını kontrol et
