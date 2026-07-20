# IronBorn İDA — Simülasyon Başlatma Kılavuzu

## Gereksinimler

```bash
source /opt/ros/humble/setup.bash
source ~/ironborn_ws/install/setup.bash
export GZ_SIM_RESOURCE_PATH=$HOME/ida_sim/models:$HOME/ironborn_ws/models
```

> **Not:** `.bashrc`'ye eklemek için bir kez çalıştır:
> ```bash
> echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
> echo "source ~/ironborn_ws/install/setup.bash" >> ~/.bashrc
> echo "export GZ_SIM_RESOURCE_PATH=\$HOME/ida_sim/models:\$HOME/ironborn_ws/models" >> ~/.bashrc
> ```

---

## 1. Workspace Derle (ilk kurulumda veya kod değişikliğinde)

```bash
cd ~/ironborn_ws
colcon build --symlink-install
source install/setup.bash
```

---

## 2. Simülasyonu Başlat

### Tam Sistem — SLAM aktif (önerilen)

```bash
ros2 launch ironborn_vision tam_sistem.launch.py
```

**Başlangıç sırası (slam:=true varsayılan):**
- `t=0s`  → Gazebo Garden açılır, parkur yüklenir ve RViz2 başlatılır
- `t=3s`  → ROS↔Gazebo bridge (sensörler + thrusterlar)
- `t=6s`  → `slam_konum_yayinci` başlar — `odom→base_link` ve `map→odom` (identity) TF ağacını kurar
- `t=8s`  → `slam_toolbox` başlar — harita oluşturma ve döngü kapatma devralır
- `t=9s`  → Tüm İronborn node'ları başlar (PID, waypoint, görev, sağlık kontrolü…)

> **map→odom TF notu:** `slam_konum_yayinci`, slam_toolbox başlayana kadar identity `map→odom`
> TF yayınlar. Bu sayede harita parkur eksenine hizalı başlar (eğik harita sorunu giderildi).

### SLAM olmadan (hızlı test)

```bash
ros2 launch ironborn_vision tam_sistem.launch.py slam:=false
```

### Farklı parkurlar

```bash
ros2 launch ironborn_vision tam_sistem.launch.py parkur:=2
ros2 launch ironborn_vision tam_sistem.launch.py parkur:=3
```

> **Not:** `parkur:=N` argümanı sadece LiDAR node'unun davranışını değiştirir.
> Araç hangi parkurda olduğunu **x-pozisyonuna göre otomatik** tespit eder:
> `PARKUR1` → `x > 8m` | `PARKUR2` → `x > 48m` | `PARKUR3` → `x > 95m`

### Görüntü pencereleri açık

```bash
ros2 launch ironborn_vision tam_sistem.launch.py display:=true
```

---

## 3. Sistem Sağlık Kontrolü

`sistem_saglik_kontrolu` node'u otomatik olarak t=9s'de başlar. Tüm bileşenler 5 saniye aktif kaldığında terminalde şunu görürsün:

```
╔══════════════════════════════════════════╗
║          ✓  SİSTEM HAZIR  ✓              ║
║  Tüm kritik bileşenler aktif ve sağlıklı ║
╚══════════════════════════════════════════╝
```

Eksik bileşen varsa hangi node/topic'in eksik olduğu açıkça yazılır ve göreve **başlatılmaz**.

---

## 4. Görevi Başlat

"SİSTEM HAZIR" çıktısını gördükten sonra **ayrı bir terminalde**:

```bash
source /opt/ros/humble/setup.bash && source ~/ironborn_ws/install/setup.bash

# Görevi başlat (BEKLE → BASLANGIC)
ros2 service call /ironborn/gorev/baslat std_srvs/srv/Trigger {}

# Acil durdur
ros2 service call /ironborn/gorev/acil_dur std_srvs/srv/Trigger {}

# Güvenliği sıfırla
ros2 service call /ironborn/guvenlik/sifirla std_srvs/srv/Trigger {}
```

> **Önemli:** Servis çağrılana kadar araç hareket etmez. Sistem BEKLE durumunda bekler.

---

## 5. Manuel Kontrol (Otonom Devre Dışı)

Sistemi başlat ama görevi başlatma. Ardından istediğin komutları gönder:

```bash
# İleri git (sürekli yayın — 10 Hz)
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.5}, angular: {z: 0.0}}"

# Sola dön
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.3}, angular: {z: 0.5}}"

# Sağa dön
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.3}, angular: {z: -0.5}}"

# Durdur
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}"
```

> **Not:** `guvenli_durdurma` 3 saniye sessizlikte motorları durdurur.
> Manuel komut verirken mutlaka `-r 10` (sürekli yayın) kullan.

---

## 6. RViz2 ile İzleme

> **Not:** Artık `tam_sistem.launch.py` çalıştırıldığında RViz2 **otomatik olarak** Gazebo ile birlikte açılır. Görevi ve SLAM haritasını doğrudan bu pencereden izleyebilirsin.

RViz2'yi kapatmak istersen başlatırken argüman ekleyebilirsin:
```bash
ros2 launch ironborn_vision tam_sistem.launch.py rviz:=false
```

---

### Yöntem A — Sadece Kameraları (OpenCV Pencereleri) Açmak İçin

RViz zaten açıldığı için, eğer duba ve renk tespiti kamera pencerelerini de görmek istersen **Terminal 2** açıp şunu yaz:

```bash
source /opt/ros/humble/setup.bash && source ~/ironborn_ws/install/setup.bash

# Kamera görüntüleri (OpenCV pencereleri)
ros2 launch ironborn_vision monitor.launch.py rviz:=false
```

Bu komut şunları açar:
- 📹 `"IDA Kamera — Duba Tespiti"` → OpenCV penceresi (`/ironborn/duba/goruntu`)
- 📹 `"İHA Kamera — Renk Tespiti"` → OpenCV penceresi (`/ironborn/camera2/image_raw`)
- 📹 `"Ham Kamera"` → OpenCV penceresi (`/ironborn/camera/image_raw`)

**Seçenekler:**

```bash
# Hedef angajman penceresini kapat
ros2 launch ironborn_vision monitor.launch.py rviz:=false show_hedef:=false
```

---

### Yöntem B — Boş RViz2 Aç, Kendine Ekle (Gelişmiş)

**Terminal 2** açıp şunu yaz:

```bash
source /opt/ros/humble/setup.bash && source ~/ironborn_ws/install/setup.bash

ros2 run rviz2 rviz2
```

RViz2 açıldıktan sonra **sol altta "Add" butonuna** bas ve şu Display'leri ekle:

| Add Tipi | Topic / Ayar | Fixed Frame | Ne Gösterir |
|---|---|---|---|
| **Map** | `/map` | `map` | SLAM haritası (gri = bilinmeyen, beyaz = boş, siyah = engel) |
| **LaserScan** | `/ironborn/lidar/scan` | `map` | Anlık LiDAR noktaları (renkli mesafeye göre) |
| **Path** | `/slam/path` | `map` | Aracın geçtiği rota çizgisi |
| **Odometry** | `/ironborn/slam/konum` | `map` | Araç yön oku |
| **TF** | — | `map` | Tüm TF çerçeveleri |
| **MarkerArray** | `/ironborn/lidar/marker_kume` | `map` | Tespit edilen engel/duba kümeleri |
| **Image** | `/ironborn/camera/image_raw` | — | Ham kamera görüntüsü |

> **Fixed Frame:**
> - SLAM açıksa → `map` yaz
> - SLAM kapalıysa (`slam:=false`) → `odom` yaz

**Config dosyasını kaydet (bir daha kurmamak için):**
RViz2 menüsünden → `File → Save Config As` →
`~/ironborn_ws/src/ironborn_vision/config/benim_izleyici.rviz`

Sonraki sefer doğrudan aç:

```bash
ros2 run rviz2 rviz2 -d ~/ironborn_ws/src/ironborn_vision/config/benim_izleyici.rviz
```

---

### Hızlı Referans: Terminal Düzeni

```
┌─────────────────────┬─────────────────────────────────────┐
│   Terminal 1        │   Terminal 2                        │
│                     │                                     │
│  ros2 launch        │  source /opt/ros/humble/setup.bash  │
│  ironborn_vision    │  source ~/ironborn_ws/install/setup │
│  tam_sistem.launch  │                                     │
│  .py                │  # Görevi başlat                    │
│                     │  ros2 service call /ironborn/...    │
│  (Gazebo ve RViz2   │                                     │
│   burada açılır)    │                                     │
├─────────────────────┼─────────────────────────────────────┤
│   Terminal 3 (opsiyonel — kamera pencereleri için)         │
│                                                            │
│  source /opt/ros/humble/setup.bash                         │
│  source ~/ironborn_ws/install/setup.bash                   │
│  ros2 launch ironborn_vision monitor.launch.py rviz:=false │
└────────────────────────────────────────────────────────────┘
```

---


## 7. Terminal ASCII Harita

`slam_konum_yayinci` 2 saniyede bir terminale ASCII harita çizer (varsayılan açık):

```
┌────────────────────────────────────────────────────────────┐
│·····················███···································│
│····················█████··································│
│··················· ▲ ·····································│ ← araç
│····················████···································│
└────────────────────────────────────────────────────────────┘
  Konum: (23.4, 0.1)  SLAM: AKTİF  Rota: 117 poz
```

Kapatmak için:
```bash
ros2 param set /slam_konum_yayinci ascii_harita false
```

---

## 8. Durum İzleme

```bash
# Görev durumu (BEKLE → BASLANGIC → PARKUR1 → P1P2_GECIS → PARKUR2 → ...)
ros2 topic echo /ironborn/gorev/durum

# Araç konumu (SLAM-düzeltmeli)
ros2 topic echo /ironborn/slam/konum

# Araç hız komutu
ros2 topic echo /cmd_vel

# PID durumu (JSON — heading hatası, linear_x, angular_z)
ros2 topic echo /ironborn/pid/durum

# Waypoint mesafesi
ros2 topic echo /ironborn/nav/hedefe_mesafe

# LiDAR engel durumu (TEMIZ / TEHLIKE / KRITIK)
ros2 topic echo /ironborn/lidar/durum

# LiDAR kaçınma yönü
ros2 topic echo /ironborn/lidar/kacinma_yon

# Hedef angajman durumu (Parkur-3)
ros2 topic echo /ironborn/hedef/tespit

# Güvenlik durumu
ros2 topic echo /ironborn/guvenlik/durum

# Tüm topic'leri listele
ros2 topic list | grep ironborn
```

---

## 9. Sensör Frekansı Kontrol

```bash
ros2 topic hz /ironborn/lidar/scan      # ~25 Hz beklenir
ros2 topic hz /model/ironborn/odometry  # ~50 Hz beklenir
ros2 topic hz /ironborn/navsat          # ~10 Hz beklenir
ros2 topic hz /ironborn/imu             # ~100 Hz beklenir
ros2 topic hz /map                      # ~0.3 Hz beklenir (slam_toolbox)
ros2 topic hz /cmd_vel                  # ~20 Hz beklenir (PID döngüsü)
```

---

## 10. PID Parametre Ayarı (runtime — çalışırken değiştir)

Mevcut varsayılan değerler:

```bash
# ── Heading PID — §5.3.1 Pixhawk uyumlu adlar (STEER2SRV) ──────────────
ros2 param set /pid_kontrolcu STEER2SRV_P 1.0
ros2 param set /pid_kontrolcu STEER2SRV_I 0.005
ros2 param set /pid_kontrolcu STEER2SRV_D 2.0

# ── Hız kontrolü — §5.3.1 Pixhawk uyumlu adlar (CRUISE) ─────────────────
ros2 param set /pid_kontrolcu CRUISE_SPEED 1.5       # hedef hız m/s
ros2 param set /pid_kontrolcu CRUISE_THROTTLE 50.0   # motor gücü %

# ── Ek PID ayarları ──────────────────────────────────────────────────────
# Hız ve angular sınır
ros2 param set /pid_kontrolcu max_hiz 1.5
ros2 param set /pid_kontrolcu max_angular 0.7

# Pure Pursuit lookahead (m) — büyütmek = daha düz seyir, küçültmek = daha hassas dönüş
ros2 param set /pid_kontrolcu lookahead_m 6.0

# Dead-band (derece) — bu açı altındaki hataları yoksay
ros2 param set /pid_kontrolcu deadband_deg 5.0

# Low-pass filtre (0.0–1.0) — küçük = daha yumuşak, büyük = daha tepkili
ros2 param set /pid_kontrolcu lp_alpha 0.20
```

**Zig-zag hâlâ varsa:** `lookahead_m` artır (6→8) veya `lp_alpha` düşür (0.20→0.15)
**Araç yavaş dönüyorsa:** `lookahead_m` azalt (6→4) veya `STEER2SRV_P` artır (1.0→1.2)

> **Not:** `STEER2SRV_P/I/D` değerleri Mission Planner üzerinden Pixhawk'a da aynı adlarla yazılabilir.


---

## 11. Yaygın Hatalar

| Hata | Çözüm |
|------|-------|
| `No module named 'ironborn_vision'` | `colcon build` + `source install/setup.bash` |
| Topic'ler gelmiyor | `ros2 node info /ros_gz_bridge` ile bridge'i kontrol et |
| Araç hareket etmiyor | `ros2 service call /ironborn/gorev/baslat std_srvs/srv/Trigger {}` çağrıldı mı? |
| Araç zig-zag yapıyor | `lookahead_m` artır (→8) veya `lp_alpha` düşür (→0.15) |
| Harita eğik görünüyor | slam_toolbox'ın t=8s'de başladığını doğrula; `slam_konum_yayinci` açık mı? |
| SLAM harita gelmiyor | `ros2 pkg list \| grep slam` — slam_toolbox kurulu mu? |
| GPS (0,0) geliyor | `parkur.sdf` içinde `<spherical_coordinates>` var mı? |
| `cv_bridge` hatası | `sudo apt install ros-humble-cv-bridge` |
| Model bulunamıyor | `GZ_SIM_RESOURCE_PATH` export edildi mi? |
| Gazebo açılmıyor | `echo $DISPLAY` — display değişkeni ayarlı mı? |
| Waypoint atlanıyor | `lookahead_m` azalt (→4); overshoot logu kontrol et |
| "SİSTEM HAZIR" gelmedi | `ros2 node list` — hangi node eksik? |
| CSRT tracker çalışmıyor | `python3 -c "import cv2; print(cv2.TrackerCSRT_create())"` |

---

## 12. Node Listesi (tam sistem)

| Node | Görev |
|------|-------|
| `slam_konum_yayinci` | TF ağacı (`odom→base_link`, `map→odom` identity), SLAM konum yayını, ASCII harita |
| `slam_toolbox` | LiDAR SLAM, harita (`/map`), döngü kapatma, `map→odom` TF devralır |
| `diferansiyel_surucu` | `cmd_vel` → `port_thrust` / `stbd_thrust` dönüştürür |
| `lidar_okuyucu` | LiDAR engel tespiti + kaçınma yönü |
| `duba_tespiti` | GİA pipeline + turuncu/sarı duba tespiti |
| `iha_renk` | Plaka rengi kilitleme (Parkur-3) |
| `hedef_angajman` | CSRT tracker + temas yakın sinyali + yön hatası (Parkur-3) |
| `gorev_yoneticisi` | State machine: `BEKLE→BASLANGIC→PARKUR1→P1P2_GECIS→PARKUR2→P2P3_GECIS→PARKUR3→TAMAMLANDI` |
| `pid_kontrolcu` | Pure Pursuit + dead-band + low-pass + speed ramp → `cmd_vel` |
| `waypoint_navigasyon` | GN waypoint takibi + overshoot tespiti |
| `guvenli_durdurma` | 3s sessizlikte acil durdurma |
| `telemetri_kaydedici` | CSV telemetri kaydı |
| `sistem_saglik_kontrolu` | Tüm node/topic sağlık kontrolü → "SİSTEM HAZIR" |
