#!/usr/bin/env python3
"""
pid_kontrolcu.py — IronBorn USV Kontrol Algoritması (KTR §5.3.1)
TEKNOFEST 2026 İDA Yarışması

KTR §5.3 — KONTROL, GÜDÜM VE NAVİGASYON ZİNCİRİ

  1. NAVİGASYON (§5.3.3 — slam_konum_yayinci):
     GPS + IMU sensör füzyonu → EKF → anlık konum + yönelim
     GPS zayıfladığında IMU devreye girer (odom fallback)
     Üretilen konum: /ironborn/slam/konum → waypoint algoritmasına iletilir

  2. GÜDÜM (§5.3.2 — gorev_yoneticisi + waypoint_navigasyon):
     Konum bilgisini alır → hedef rotayı planlar → yön düzeltmelerini hesaplar
     Parkur-1/2 → Waypoint Takip (Pure Pursuit / LOS) + basit LiDAR kaçınma-yönü
     Kamikaze   → HSV tabanlı görüntü işleme güdümü
     Çıktı: /ironborn/gorev/hedef_nokta + /ironborn/gorev/gudum_modu

  3. KONTROL (§5.3.1 — bu node):
     Güdüm çıktılarını referans alarak hız ve yön parametrelerini ayarlar
     Çevresel etkiler (rüzgar, dalga, akıntı) karşısında rotayı kararlı tutar
     İki bağımsız PID döngüsü:
       Heading PID : Pure Pursuit lookahead → angular.z  (STEER2SRV_P/I/D)
       Hız PID     : mesafe temelli         → linear.x   (CRUISE_SPEED)

KTR §5.3.1 — PID Kontrol (Pixhawk 2.4.8 uyumlu parametre adları):
  Yön kontrolü : STEER2SRV_P (Kp), STEER2SRV_I (Ki), STEER2SRV_D (Kd)
  Hız kontrolü : CRUISE_SPEED (hedef hız m/s), CRUISE_THROTTLE (motor gücü %)
  Kazanç değerleri Mission Planner üzerinden de ayarlanabilir.

Ek özellikler:
  • Dead-band ±3° — küçük heading hatalarında motor komutu sıfır
  • Low-pass filtre — cmd_vel ani değişimini yumuşat
  • Speed ramp — waypoint yakınında hızı kademeli düşür
"""
import json
import math
from dataclasses import dataclass, field
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix


# ─── Saf yardımcı fonksiyonlar ──────────────────────────────────────────────

def quat_yaw(x: float, y: float, z: float, w: float) -> float:
    """Quaternion'dan yalnızca yaw (z ekseni) açısını çıkarır (rad)."""
    t3 = 2.0 * (w * z + x * y)
    t4 = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(t3, t4)


def normalize_aci(aci: float) -> float:
    """Açıyı [-π, π] aralığına normalize eder."""
    while aci > math.pi:
        aci -= 2.0 * math.pi
    while aci < -math.pi:
        aci += 2.0 * math.pi
    return aci


def gps_yerel(
    lat: float, lon: float,
    lat0: float, lon0: float,
) -> Tuple[float, float]:
    """WGS84 GPS koordinatını yerel düzleme (metre) dönüştürür."""
    dy = (lat - lat0) * 111320.0
    dx = (lon - lon0) * math.cos(math.radians(lat0)) * 111320.0
    return dx, dy


# ─── PID veri sınıfı ────────────────────────────────────────────────────────

@dataclass
class PID:
    """
    Tek PID kanalı için parametre ve durum saklayıcısı.

    integral_sinir : anti-windup üst sınırı (±)
    """
    kp: float
    ki: float
    kd: float
    integral_sinir: float = float('inf')
    _integral: float = field(default=0.0, init=False, repr=False)
    _onceki:   float = field(default=0.0, init=False, repr=False)
    _ilk_cagri: bool = field(default=True, init=False, repr=False)

    def hesapla(self, hata: float, dt: float) -> float:
        self._integral += hata * dt
        if math.isfinite(self.integral_sinir):
            self._integral = max(
                min(self._integral, self.integral_sinir),
                -self.integral_sinir,
            )
        # DÜZELTME (KRİTİK — sıfırlama sonrası türev şoku, canlı testte
        # kanıtlandı): sifirla() _onceki'yi 0.0'a döndürüyordu; hemen
        # ardından gelen hesapla() çağrısı GERÇEK bir değişim oranı yerine
        # (hata-0)/dt hesaplıyordu. Mod geçişinde hata sıfır değilse (çoğu
        # zaman öyle — ör. ENGEL_KACIN→ANGAJMAN geçişinde araç henüz tam
        # yaw=0'da değilken), bu kd*hata/dt büyüklüğünde SAHTE bir türev
        # darbesi üretiyordu (dt=0.05s, kd=0.6 ile 12 kat büyütme!) — tek
        # bir döngüde aracı sert bir şekilde savurup, görsel geri bildirim
        # gelene kadar (veya hiç gelmezse) o (yanlış) yönde onlarca metre
        # boyunca düzeltmeden bırakıyordu. Artık sıfırlamadan sonraki İLK
        # çağrıda türev katkısı 0 kabul edilir (henüz gerçek bir "değişim
        # oranı" ölçülemez) — yalnızca P (+I) kullanılır.
        if self._ilk_cagri:
            turev = 0.0
            self._ilk_cagri = False
        else:
            turev = (hata - self._onceki) / dt if dt > 1e-6 else 0.0
        self._onceki = hata
        return self.kp * hata + self.ki * self._integral + self.kd * turev

    def sifirla(self):
        self._integral = 0.0
        self._onceki   = 0.0
        self._ilk_cagri = True


# ─── Node ───────────────────────────────────────────────────────────────────

class PIDKontrolcu(Node):
    """
    IronBorn katamaran USV için iki-döngülü PID kontrolcüsü.

    Pure Pursuit: anlık hedefe değil, lookahead mesafesindeki yola bakan noktaya yönel.
    Dead-band: ±DEADBAND_RAD altındaki heading hatalarında angular.z = 0.
    Low-pass filtre: komut yumuşatma → zig-zag bastırma.
    Speed ramp: waypoint yakınında hızı kademeli düşür.
    """

    _MOD_MAX_HIZ: dict = {
        'SLALOM':      1.5,
        'ENGEL_KACIN': 1.0,
        # DÜZELTME (Parkur-3 çok yavaş — canlı testte doğrulandı): 0.3 m/s
        # sabit tavan, Parkur-3 kısayken (giriş→hedef ~10m) makul bir
        # "yavaş kamikaze yaklaşması" veriyordu. Parkur-3 uzunluğu artırılınca
        # (giriş→hedef ~45m) bu sabit tavan TÜM yaklaşmayı (uzaktaki düz
        # seyir dahil) gereksiz yere sürünme hızına düşürdü. _pure_pursuit
        # zaten mesafeye göre kademeli bir hız rampası uyguluyor (mesafe>6m
        # tam hız, mesafe<2m yavaşlama, mesafe<0.8m sürünme) — asıl "yavaş,
        # kontrollü temas" ihtiyacı zaten SON birkaç metrede bu rampayla
        # karşılanıyor. Tavan 1.0'a çıkarıldı — uzak mesafede rampa cruise
        # hızını kullanabiliyor, yakın mesafede aynı rampa hâlâ yavaşlatıyor.
        'ANGAJMAN':    1.0,
        'DUR':         0.0,
    }

    # Dead-band: ±3° = 0.0524 rad
    DEADBAND_RAD: float = math.radians(3.0)

    # Low-pass filtre katsayısı (0=tam filtreli, 1=filtresiz)
    LP_ALPHA: float = 0.20

    # Pure Pursuit lookahead mesafesi (m)
    # DÜZELTME (waypoint'ten hassas geçiş): 6.0m'lik eski değerde overshoot
    # korumasının dot-product kilidi hedefe 6m kalana kadar aktifti; LiDAR
    # kaçınma manevrası sırasında araç anlık olarak hedeften ters yöne
    # baksa bile o anki (yanlış) yöne kilitlenip waypoint'in tam merkezine
    # yönelmeden bir sonrakine geçebiliyordu.
    # DÜZELTME (güvenlik regresyonu — Parkur-2 çarpışması): 1.2m'ye kadar
    # düşürmek, korumanın (hedeften ters bakınca mevcut yönü koru) yalnızca
    # ÇOK dar (1.2m) bir bölgede çalışmasına yol açtı. gorev_yoneticisi'nde
    # hedef, kaçınma manevrasıyla y kaydığında birkaç metre "aracın arkasında"
    # kalabiliyordu (o kısım artık ayrıca düzeltildi) — ama o anlarda 1.2m'lik
    # dar koruma bölgesi yetersizdi: araç 1.2-5m aralığında korumasız kalıp
    # doğrudan arkasındaki hedefe dönmeye çalışıyor, dubaların ortasında
    # kontrolsüz bir manevraya (çarpışmaya) yol açıyordu. 2.5m — hem eski
    # 6.0m'nin erken-kilit sorununu önleyecek kadar küçük, hem de ani
    # ters-yön hedeflerine karşı yeterli koruma payı bırakacak kadar büyük.
    LOOKAHEAD_M: float = 2.5

    def __init__(self):
        super().__init__('pid_kontrolcu')

        # ── Parametreler — §5.3.1 Pixhawk 2.4.8 + launch uyumlu ────────
        # DÜZELTME: launch kp_heading/ki_heading/kd_heading yolluyor,
        # STEER2SRV_P/I/D ise Pixhawk adları. İkisini de tanımla;
        # STEER2SRV_P, kp_heading'in default'una eşit başlar — launch
        # hangisini yollarsa o etkin olur (ROS2 param override kuralı).
        self.declare_parameter('kp_heading',  0.6)   # launch'tan gelir
        self.declare_parameter('ki_heading',  0.002)
        self.declare_parameter('kd_heading',  0.6)
        self.declare_parameter('STEER2SRV_P', -1.0)  # -1 = kp_heading'e fallback
        self.declare_parameter('STEER2SRV_I', -1.0)
        self.declare_parameter('STEER2SRV_D', -1.0)
        # Hız — Pixhawk: CRUISE_SPEED / CRUISE_THROTTLE
        self.declare_parameter('CRUISE_SPEED',    1.5)  # Hedef hız (m/s)
        self.declare_parameter('CRUISE_THROTTLE', 50.0) # Motor gücü (%)
        # Hız PID
        self.declare_parameter('kp_hiz',      1.2)
        self.declare_parameter('ki_hiz',      0.05)
        self.declare_parameter('kd_hiz',      0.2)
        self.declare_parameter('max_hiz',     1.5)
        self.declare_parameter('max_angular', 0.8)
        self.declare_parameter('update_hz',   20.0)
        self.declare_parameter('lookahead_m', self.LOOKAHEAD_M)
        self.declare_parameter('deadband_deg', 3.0)
        self.declare_parameter('lp_alpha',    0.35)   # LP_ALPHA artırıldı: donmuş komut önleme
        # DÜZELTME (DWA sistemi iptal edildi — kanıtlanmış basit yaklaşıma
        # dönüş): gerçek zamanlı hız-uzayı DWA arama canlı Gazebo testlerinde
        # istikrarsız kaldı (donma, daire çizme, kalıcı kilitlenme). Parkur-2
        # artık Parkur-1 ile aynı Pure Pursuit + PID waypoint takibini
        # kullanır; LiDAR yalnızca basit bir kaçınma-yönü düzeltmesiyle katkı
        # verir (bkz. kacinma_gain, _cb_kacinma).
        # DÜZELTME (yetersiz manevra): 0.8 kazancı, canlı testte tehlike
        # algılandığında (Ileri<1.5m, hatta bazen <0.5m KRİTİK'e yakın)
        # yalnızca ~0.1-0.2m'lik zayıf bir sapma üretiyordu — İDA dubaların
        # arasından net bir şekilde kaçamıyordu. 1.6'ya çıkarıldı.
        self.declare_parameter('kacinma_gain', 1.6)  # LiDAR kaçınma-yönü kazancı (rad/s başına)
        self._kacinma_gain = self.get_parameter('kacinma_gain').value

        self._max_hiz     = self.get_parameter('max_hiz').value
        self._max_angular = self.get_parameter('max_angular').value
        hz                = self.get_parameter('update_hz').value
        self._dt          = 1.0 / hz
        self._lookahead   = self.get_parameter('lookahead_m').value
        self._deadband    = math.radians(self.get_parameter('deadband_deg').value)
        self._lp_alpha    = self.get_parameter('lp_alpha').value

        # §5.3.1 Pixhawk parametre değerleri
        self._cruise_speed    = self.get_parameter('CRUISE_SPEED').value
        self._cruise_throttle = self.get_parameter('CRUISE_THROTTLE').value

        # Güdüm modu izleme (§5.3.2)
        self._gudum_modu: str = 'DUR'

        # ── PID nesneleri: kp_heading öncelikli, STEER2SRV_P override ──
        # Eğer STEER2SRV_P > 0 verilmişse onu kullan; -1 = fallback kp_heading
        _raw_p = self.get_parameter('STEER2SRV_P').value
        _raw_i = self.get_parameter('STEER2SRV_I').value
        _raw_d = self.get_parameter('STEER2SRV_D').value
        steer_p = _raw_p if _raw_p > 0.0 else self.get_parameter('kp_heading').value
        steer_i = _raw_i if _raw_i > 0.0 else self.get_parameter('ki_heading').value
        steer_d = _raw_d if _raw_d > 0.0 else self.get_parameter('kd_heading').value
        self._pid_heading = PID(
            kp=steer_p,
            ki=steer_i,
            kd=steer_d,
            integral_sinir=0.3,
        )
        self._pid_hiz = PID(
            kp=self.get_parameter('kp_hiz').value,
            ki=self.get_parameter('ki_hiz').value,
            kd=self.get_parameter('kd_hiz').value,
        )

        # DÜZELTME (KRİTİK — ANGAJMAN'da görsel hata hiç sıfıra
        # yakınsamıyordu, bkz. _dongu() içindeki not): görsel servo artık
        # Pure Pursuit heading PID'inin üzerine eklenen bir düzeltme değil,
        # kendi bağımsız PID'i.
        # DÜZELTME (kd_gorsel=0.4 → şiddetli salınım, canlı testte
        # kanıtlandı: y konumu +6.6'ya, sonra -20.5'e savruldu): kamera
        # karesi ~10-15Hz'de gelirken kontrol döngüsü 20Hz'de çalışıyor;
        # self._goruntu_yon (zaten alpha=0.15 ile yumuşatılmış) yalnızca
        # yeni bir kare geldiği anda basamak şeklinde değişiyor, ARA
        # döngülerde sabit kalıyor. hesapla()'nın türev terimi bu basamağı
        # dt=0.05s'e bölünce dev bir anlık türev tepkisi üretiyor (tek bir
        # kare değişimi max_angular kelepçesini tek başına doyurabiliyor).
        # Görüntü hatası zaten üstel yumuşatma ile filtrelendiğinden ikinci
        # bir türev katmanına gerek yok — kd_gorsel=0.
        # DÜZELTME (kp_gorsel=1.0 → hedef kareden tamamen çıktı, canlı
        # testte kanıtlandı): rakip yay tamamen kaldırıldığında görsel
        # servo TAMAMEN serbest kaldı; kp=1.0 ile ilk gerçek tespitte aracı
        # o kadar sert döndürdü ki hedef duba kamera FOV'undan tamamen
        # çıktı. kp=0.35 (yaysız) da tek başına yeterli olmadı — bkz.
        # aşağıdaki ANGAJMAN_PP_AGIRLIK notu, asıl çözüm zayıf yayın geri
        # eklenmesiydi. kp_gorsel=0.6: orta düzeyde bir görsel yetki,
        # zayıf yayla (0.15) birlikte hem FOV dışına savrulmayı önleyecek
        # kadar yumuşak hem de gerçek yakınsama için yeterince güçlü.
        self.declare_parameter('kp_gorsel', 0.6)
        self.declare_parameter('ki_gorsel', 0.0)
        self.declare_parameter('kd_gorsel', 0.0)
        self._pid_gorsel = PID(
            kp=self.get_parameter('kp_gorsel').value,
            ki=self.get_parameter('ki_gorsel').value,
            kd=self.get_parameter('kd_gorsel').value,
            integral_sinir=0.3,
        )
        # DÜZELTME (bkz. _dongu() ANGAJMAN notu): Pure Pursuit heading
        # PID'inin ANGAJMAN modundaki ÇOK ZAYIF kalıntı ağırlığı — kamera
        # görüşü kaybolduğunda aracı sınırsız savrulmaktan koruyan "gevşek
        # tasma". 0.15: canlı testte kanıtlanan iki aşırı uçtan (1.0 =
        # tam yay, hiç yakınsamıyor; 0.0 = yay yok, FOV dışına savruluyor)
        # arada, kalıcı denge hatasını ihmal edilebilir düzeyde tutacak
        # kadar küçük bir değer.
        self.declare_parameter('angajman_pp_agirlik', 0.15)
        self._angajman_pp_agirlik = self.get_parameter('angajman_pp_agirlik').value

        # ── Sensör snapshot'ları ──────────────────────────────────────────
        self._odom_x: float = 0.0
        self._odom_y: float = 0.0
        self._yaw:    float = 0.0
        self._hiz:    float = 0.0

        # ── Basit LiDAR kaçınma-yönü (ENGEL_KACIN modu) ───────────────────
        self._lidar_kacinma: float = 0.0   # /ironborn/lidar/kacinma_yon (-1..+1)

        self._gps_ref: Optional[Tuple[float, float]] = None
        self._gps_x:   float = 0.0
        self._gps_y:   float = 0.0

        self._hedef_x: float = 0.0
        self._hedef_y: float = 0.0
        self._mod:     str   = 'DUR'
        self._gorev_durum: str = 'BEKLE'

        self._lidar_durum:    str   = 'TEMIZ'
        self._goruntu_yon:    float = 0.0

        # ── Low-pass filtre durumu ────────────────────────────────────────
        self._prev_angular: float = 0.0
        self._prev_linear:  float = 0.0

        # ── Büyük heading hatası dönüş modu — histerezis (bkz. _dongu) ────
        self._donus_modunda: bool = False

        # ── Mod geçiş takibi: LP filtresi sifirlanmak için ───────────────────
        # Mod değişiminde bir önceki moddan taşınan angular/linear komutlar
        # ve PID iç durumları yeni moda kilit yaratabilir; her mod
        # değişiminde LP filtresi ve tüm PID durumları sıfırlanır.
        self._onceki_mod: str = ''

        # ── Publisherlar ──────────────────────────────────────────────────
        self._pub_cmd   = self.create_publisher(Twist,  '/cmd_vel',            10)
        self._pub_durum = self.create_publisher(String, '/ironborn/pid/durum', 10)

        # ── Subscriberlar ─────────────────────────────────────────────────
        # KTR §5.3.3: GPS+IMU EKF füzyonu çıktısını kullan (ham Gazebo odom değil)
        self.create_subscription(
            Odometry,  '/ironborn/slam/konum',           self._cb_odom,        10)
        self.create_subscription(
            NavSatFix, '/ironborn/navsat',               self._cb_navsat,      10)
        self.create_subscription(
            Point,     '/ironborn/gorev/hedef_nokta',    self._cb_hedef,       10)
        self.create_subscription(
            String,    '/ironborn/gorev/mod',            self._cb_mod,         10)
        self.create_subscription(
            String,    '/ironborn/gorev/durum',          self._cb_gorev_durum, 10)
        # Basit LiDAR kaçınma-yönü (ENGEL_KACIN modu, DWA sistemi iptal edildi)
        self.create_subscription(
            Float32,   '/ironborn/lidar/kacinma_yon',    self._cb_kacinma,     10)
        self.create_subscription(
            Float32,   '/ironborn/hedef/yon_hatasi',     self._cb_yon_hat,     10)
        self.create_subscription(
            String,    '/ironborn/lidar/durum',          self._cb_lidar_dur,   10)
        # §5.3.2 Güdüm modu: gorev_yoneticisi → kontrol katmanına
        self.create_subscription(
            String,    '/ironborn/gorev/gudum_modu',     self._cb_gudum_modu,  10)

        self.create_timer(self._dt, self._dongu)

        self.get_logger().info(
            f'PIDKontrolcu başlatıldı (§5.3.1 KGN Kontrol Katmanı) | '
            f'hz={hz:.0f} STEER2SRV_P={steer_p} '
            f'CRUISE_SPEED={self._cruise_speed}m/s deadband={math.degrees(self._deadband):.1f}° '
            f'lp_alpha={self._lp_alpha}'
        )

    # ════════════════════════════════════════════════════════════════════════
    # PURE PURSUIT — lookahead hedef noktası hesabı
    # ════════════════════════════════════════════════════════════════════════

    def _pure_pursuit_yaw(self, pos_x: float, pos_y: float) -> Tuple[float, float]:
        """
        Pure Pursuit: lookahead mesafesindeki ara noktaya yönel.

        Overshoot koruması: araç hedefi geçmişse (dot product < 0)
        mevcut yönü koru — 180° flip yapıp durma.

        Returns:
            (hedef_yaw_rad, mesafe_m)
        """
        dx = self._hedef_x - pos_x
        dy = self._hedef_y - pos_y
        mesafe = math.hypot(dx, dy)

        if mesafe < 1e-3:
            return self._yaw, 0.0

        # DÜZELTME (araç ilerlemiyor / sürekli dönerek sürüklenme): overshoot
        # koruması eskiden mesafeden bağımsız çalışıyordu — araç hedeften
        # 20m uzaktayken bile, dönüş sırasında geçici olarak >90° yanlış
        # yöne bakarsa (normal bir durum, örn. büyük başlangıç heading
        # hatasında yerinde dönerken) "hedefi geçmiş" sanıp mevcut (yanlış)
        # yönü kalıcı hedef olarak kilitliyordu. Bu noktadan sonra hata_yaw
        # sürekli ~0 hesaplanıyor, PID hiç düzeltme yapmıyor, araç cruise
        # hızında yanlış yöne dümdüz gidiyordu (rosbag'de yaw 0°→70°+ sürüklendi,
        # pos_x hiç ilerlemedi). Overshoot koruması yalnızca hedefe gerçekten
        # yakınken (lookahead mesafesi içinde) anlamlıdır; uzaktayken her
        # zaman gerçek yönelim hesaplanır.
        if mesafe <= self._lookahead:
            vel_x = math.cos(self._yaw)
            vel_y = math.sin(self._yaw)
            dot = dx * vel_x + dy * vel_y
            if dot < 0:
                # Araç hedefi geçmiş — mevcut yönü koru, gorev_yoneticisi'ni bekle
                return self._yaw, mesafe
            return math.atan2(dy, dx), mesafe

        # Uzak mesafe: her zaman gerçek yönelime dön (geçici yanlış hizalanma
        # dönüş sırasında normaldir, overshoot ile karıştırılmamalı).
        ux = dx / mesafe
        uy = dy / mesafe
        lx = pos_x + ux * self._lookahead
        ly = pos_y + uy * self._lookahead

        return math.atan2(ly - pos_y, lx - pos_x), mesafe

    # ════════════════════════════════════════════════════════════════════════

    # ANA PID DÖNGÜSÜ
    # ════════════════════════════════════════════════════════════════════════

    def _dongu(self):
        """
        20 Hz ana kontrol döngüsü — §5.3.1 PID Kontrol Algoritması.

        §5.3 KGN Zinciri son halkası:
          Navigasyon (§5.3.3) → Güdüm (§5.3.2) → *Kontrol (bu döngü)*

        Güdüm moduna (§5.3.2) göre çalışma — DWA sistemi iptal edildi, tüm
        modlar aynı Pure Pursuit + PID temelini kullanır:
          SLALOM/WAYPOINT_TAKIP : Pure Pursuit heading PID + hız PID
          ENGEL_KACIN           : + basit LiDAR kaçınma-yönü düzeltmesi
          ANGAJMAN              : + HSV görüntü yön hatası (kamikaze)
          DUR                   : sıfır komut, PID sıfırlanır
        """
        cmd = Twist()

        if self._gorev_durum == 'ACIL_DURDUR' or self._mod == 'DUR':
            self._pid_heading.sifirla()
            self._pid_hiz.sifirla()
            self._prev_angular = 0.0
            self._prev_linear  = 0.0
            self._pub_cmd.publish(cmd)
            self._yayinla(0.0, 0.0, 0.0, 0.0, 0.0)
            return

        pos_x, pos_y = self._odom_x, self._odom_y

        # ── Pure Pursuit: lookahead hedef yönü ───────────────────────────
        hedef_yaw, mesafe = self._pure_pursuit_yaw(pos_x, pos_y)
        mod_max = self._MOD_MAX_HIZ.get(self._mod, self._max_hiz)

        # ── Mod geçişi tespit — LP filtre + PID durumları sıfırla ─────────
        # Bir önceki moddan taşınan angular/linear komutlar ve PID iç
        # durumları yeni moda kilit yaratabilir; her mod değişiminde
        # LP filtresi ve PID sıfırlanır.
        if self._mod != self._onceki_mod:
            onceki = self._onceki_mod
            self._onceki_mod = self._mod
            self._prev_angular = 0.0
            self._prev_linear  = 0.0
            self._pid_heading.sifirla()
            self._pid_hiz.sifirla()
            self._pid_gorsel.sifirla()
            self._donus_modunda = False
            self.get_logger().info(
                f'[PID] Mod geçişi: {onceki or "(başlangıç)"}→{self._mod} '
                f'| LP+PID sıfırlandı | pos=({pos_x:.1f},{pos_y:.1f})'
            )

        # ── Hedef hız — speed ramp (§5.3.1 CRUISE_SPEED referanslı) ────
        # Görev yöneticisi waypoint geçişini X-koordinatına göre yapar;
        # waypoint'ler dubalar arasındaki kapı geçişinde yer aldığından
        # yakın mesafede yeterli yavaşlama sağlanmalı.
        cruise = min(self._cruise_speed, self._max_hiz)
        if mesafe > 6.0:
            hedef_hiz = cruise                        # tam hız
        elif mesafe > 2.0:
            # 2–6m: cruise'dan 0.35'e yumuşak iniş
            t = (mesafe - 2.0) / 4.0
            hedef_hiz = 0.35 + t * (cruise - 0.35)
        elif mesafe > 0.8:
            # 0.8–2m: 0.20 m/s
            hedef_hiz = 0.20
        else:
            # < 0.8m: 0.10 m/s, gorev_yoneticisi'ni bekle
            hedef_hiz = 0.10

        hedef_hiz = min(hedef_hiz, mod_max)

        # ── PID hesabı ────────────────────────────────────────────────
        hata_yaw = normalize_aci(hedef_yaw - self._yaw)
        hata_hiz = hedef_hiz - self._hiz

        linear_x = self._pid_hiz.hesapla(hata_hiz, self._dt)

        if self._mod == 'ANGAJMAN':
            # DÜZELTME (KRİTİK — görsel hata hiçbir zaman sıfıra
            # yakınsamıyordu, canlı testte kanıtlandı): KILIT evresinde
            # gorev_yoneticisi hedef_y'yi sürekli aracın KENDİ anlık
            # y'sine eşitliyor (_parkur3() KILIT evresi — duba konumu
            # gerçek yarışmada bilinmeyeceği için kasıtlı olarak tahmin
            # edilmiyor). Bunun sonucunda Pure Pursuit'in hedef_yaw'ı HER
            # ZAMAN ~0'dır (dünya çerçevesinde dümdüz ileri). Eskiden bu,
            # angular_pid (kp_heading ile) üzerinden yaw'ı sürekli 0'a geri
            # çeken TAM GÜÇTE bir "yay" oluşturuyordu; görsel servo terimi
            # bunun ÜZERİNE ekleniyordu (angular_z -= goruntu_yon*kazanç).
            # İki kuvvet, hatayı sıfıra değil, kp_heading ile orantılı
            # KALICI bir denge noktasına indiriyordu — canlı testte
            # yon_hatasi mesafe 4.0'dan 0.35'e düşerken bile hiç -0.3..-0.8
            # bandından çıkmadı, gerçek fiziksel temas hiç onaylanmadı.
            #
            # DÜZELTME (yayı TAMAMEN kaldırmak da yetmedi — canlı testte
            # kanıtlandı): yay tamamen kaldırılınca görsel servo tamamen
            # serbest kaldı; hedef, kısa bir görüş penceresinde (uzak
            # mesafede küçük bbox, birkaç kare) sert bir dönüşle FOV
            # dışına savruldu, kilit tamamen kayboldu (10 kareden sonra
            # _son_hedef sıfırlanıyor) ve araç o andaki (yanlış) sabit
            # yönde sonsuza dek DÜMDÜZ devam etti — iki ayrı testte de
            # (y=+6.6'dan sonra -20.5'e savrulma; y=-7.5'e sürüklenip hiç
            # dönmeme) hedef hattının tamamen dışına çıkıp güvenlik ağı/
            # zaman aşımıyla bitti. Çözüm: yayı TAMAMEN değil, ÇOK ZAYIF
            # bir ağırlıkla (ANGAJMAN_PP_AGIRLIK) geri koy — bu, kamera
            # görüşü kaybolduğunda aracı sınırsız savrulmaktan koruyan bir
            # "gevşek tasma" görevi görür, ama denge noktasındaki kalıcı
            # hatayı ihmal edilebilir düzeye indirecek kadar zayıftır
            # (bkz. denge analizi: goruntu_yon_denge = (kp_heading*ağırlık
            # / kp_gorsel) * yaw_denge — ağırlık küçüldükçe kalıcı hata da
            # küçülür).
            angular_pid_zayif = self._pid_heading.hesapla(hata_yaw, self._dt)
            angular_z = (
                angular_pid_zayif * self._angajman_pp_agirlik
                + self._pid_gorsel.hesapla(-self._goruntu_yon, self._dt)
            )
        else:
            # Dead-band: küçük heading hatalarında çıkış sıfır, ama PID durumu güncel tutulur.
            # DÜZELTME (sağa-sola salınım): hesapla() dead-band içindeyken hiç
            # çağrılmıyordu → türev hafızası (_onceki) donuk kalıyor, dead-band'den
            # her çıkışta donuk hata ile güncel hata arasındaki büyük fark kd ile
            # çarpılıp sabit büyüklükte (~0.2 rad/s) bir türev şoku üretiyordu.
            # Bu da aracın tam yakınsayacakken tekrar sapmasına, sonsuz salınıma
            # ve dolayısıyla ilerleyememesine yol açıyordu. Artık hesapla() her
            # döngüde çağrılıyor (türev/integral güncel kalıyor); çıktı yalnızca
            # dead-band dışındayken kullanılıyor.
            angular_pid = self._pid_heading.hesapla(hata_yaw, self._dt)
            if abs(hata_yaw) < self._deadband:
                angular_z = 0.0
            else:
                angular_z = angular_pid

            if self._mod in ('ENGEL_KACIN', 'SLALOM'):
                # DÜZELTME (Parkur-1'de gerçek kaçınma hiç yoktu): SLALOM modu
                # önceden yalnızca sabit waypoint'lere Pure Pursuit yapıyordu —
                # LiDAR'dan gelen hiçbir anlık kaçınma düzeltmesi eklenmiyordu.
                # İDA gerçek yarışmada duba konumlarını bilmeyeceği için Parkur-1
                # de Parkur-2 ile aynı gerçek zamanlı LiDAR kaçınma düzeltmesini
                # kullanmalı (kacinma_yon — lidar_okuyucu.py'nin anlık sektör
                # analizinden, önceden bilinen hiçbir konuma dayanmaz).
                angular_z += self._lidar_kacinma * self._kacinma_gain

            # Büyük heading hatası → yerinde dön; hız PID'ini duraklat (integral patlamasını önle)
            # DÜZELTME (dairesel hareket regresyonu): eşik pi/2'ye gevşetilmişti;
            # 45-90° hata bandında araç hem ileri gidiyor hem de max açısal hızda
            # dönüyordu → sürekli dairesel/spiral rota (RViz LiDAR izinde spiral
            # olarak görüldü). pi/4 (simülasyonda TAMAMLANDI'ya kadar test edilmiş
            # eşik — bkz. pid-nav-fixes belleği) eşiğine geri dönüldü.
            #
            # DÜZELTME (histerezis): tek eşik kullanmak, hata_yaw pi/4 sınırının
            # hemen etrafında salındığında (gerçek testte görüldü: dead-band
            # civarı gürültü + gemi hidrodinamiği) her döngüde dönüş-modu açılıp
            # kapanmasına, dolayısıyla hiz PID'inin sık sık kısa ama tam güçte
            # itki darbeleri üretmesine yol açıyordu — bu darbeler gemiyi mevcut
            # (yanlış) yönde hızlandırıp gerçek zeminde sürüklenmeyi büyütüyordu.
            # Artık dönüş moduna pi/4'te girilir, yalnızca hata pi/6'nın altına
            # düşünce çıkılır (giriş/çıkış eşiği ayrı — sık açılıp kapanmayı önler).
            #
            # DÜZELTME: bu blok ANGAJMAN modunda ARTIK çalışmıyor — o moddaki
            # hata_yaw, Pure Pursuit'in anlamsız "hedef_yaw=0" referansına
            # göre hesaplanıyor (yukarı bakınız), gerçek görsel hatayı
            # yansıtmıyor; burada kullanılırsa araç tam da hedefe doğru
            # başarıyla dönmüşken ileri hareketi yanlışlıkla durdurabilirdi.
            if abs(hata_yaw) > math.pi / 4:
                self._donus_modunda = True
            elif abs(hata_yaw) < math.pi / 6:
                self._donus_modunda = False

            if self._donus_modunda:
                linear_x = 0.0
                self._pid_hiz.sifirla()

        # ── Sınırlandırma ──────────────────────────────────────────────
        angular_z = max(min(angular_z, self._max_angular), -self._max_angular)
        linear_x  = max(min(linear_x,  mod_max), 0.0)

        # LiDAR KRITIK: hangi güdüm modunda olursa olsun ileri hareketi durdur
        if self._lidar_durum == 'KRITIK':
            linear_x = 0.0

        # ── Low-pass filtre — ani komut değişimini yumuşat ────────────────
        a = self._lp_alpha
        angular_z = a * angular_z + (1.0 - a) * self._prev_angular
        linear_x  = a * linear_x  + (1.0 - a) * self._prev_linear
        self._prev_angular = angular_z
        self._prev_linear  = linear_x

        cmd.linear.x  = float(linear_x)
        cmd.angular.z = float(angular_z)
        self._pub_cmd.publish(cmd)
        self._yayinla(hedef_yaw, hata_yaw, hata_hiz, linear_x, angular_z)

    # ════════════════════════════════════════════════════════════════════════
    # DURUM YAYINI
    # ════════════════════════════════════════════════════════════════════════

    def _yayinla(
        self,
        hedef_yaw: float,
        hata_yaw: float,
        hata_hiz: float,
        linear_x: float,
        angular_z: float,
    ):
        veri = {
            'mod':        self._mod,
            'hedef_yaw_deg':  round(math.degrees(hedef_yaw), 2),
            'mevcut_yaw_deg': round(math.degrees(self._yaw),  2),
            'hata_yaw_deg':   round(math.degrees(hata_yaw),  2),
            'hata_hiz':       round(hata_hiz,  3),
            'linear_x':       round(linear_x,  3),
            'angular_z':      round(angular_z, 3),
            'lidar':          self._lidar_durum,
            'gps_aktif':      self._gps_ref is not None,
        }
        msg = String()
        msg.data = json.dumps(veri, ensure_ascii=False)
        self._pub_durum.publish(msg)

    # ═══════════════════════════════════════════════════
    # ════════════════════
    # TOPIC CALLBACK'LERİ
    # ════════════════════════════════════════════════════════════════════════

    def _cb_odom(self, msg: Odometry):
        self._odom_x = msg.pose.pose.position.x
        self._odom_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self._yaw = quat_yaw(q.x, q.y, q.z, q.w)
        self._hiz = msg.twist.twist.linear.x

    def _cb_kacinma(self, msg: Float32):
        """Basit LiDAR kaçınma-yönü (-1..+1) — ENGEL_KACIN modu açısal katkısı."""
        self._lidar_kacinma = msg.data

    def _cb_navsat(self, msg: NavSatFix):
        if msg.status.status < 0:
            return
        lat, lon = msg.latitude, msg.longitude
        if abs(lat) < 0.01 and abs(lon) < 0.01:
            return
        if self._gps_ref is None:
            self._gps_ref = (lat, lon)
            self.get_logger().info(
                f'GPS referans noktası alındı: ({lat:.7f}°, {lon:.7f}°)'
            )
        self._gps_x, self._gps_y = gps_yerel(lat, lon, *self._gps_ref)

    def _cb_hedef(self, msg: Point):
        self._hedef_x = msg.x
        self._hedef_y = msg.y

    def _cb_mod(self, msg: String):
        self._mod = msg.data

    def _cb_gorev_durum(self, msg: String):
        self._gorev_durum = msg.data

    def _cb_yon_hat(self, msg: Float32):
        """§5.3.2 GORSEL_SERVO — HSV görüntü işleme yön hatası (kamikaze güdümü).

        DÜZELTME (dubalara yaklaşınca kendi etrafında dönme — canlı testte
        doğrulandı): hedef dubalar (kırmızı/yeşil/siyah) x=140'ta yalnızca
        4m arayla kümelenmiş; araç yaklaştıkça kamera birden fazla renkli
        cismi yakın karede görebiliyor, kare-kare tespit/CSRT gürültüsü
        yon_hatasi'nı sıçratabiliyordu. Kazanç 2.0 ile çarpılınca bu sıçrama
        aracı hızla sağa-sola savurup "kendi etrafında dönme" gibi
        görünüyordu. Ham değer yerine artık üstel yumuşatma (low-pass)
        uygulanıyor — gerçek, kalıcı bir yön hatasına hâlâ tam tepki
        verilir, ama kare-kare gürültü büyük ölçüde bastırılır.
        DÜZELTME: alpha 0.3 canlı testte salınımı tam bastırmadı (kazanç
        1.0'a düşürülmesiyle birlikte) — 0.15'e sıkılaştırıldı.
        """
        alpha = 0.15
        self._goruntu_yon = alpha * msg.data + (1.0 - alpha) * self._goruntu_yon

    def _cb_lidar_dur(self, msg: String):
        """§5.3.3 Navigasyon: LiDAR durum bilgisi (TEMIZ/TEHLIKE/KRITIK)."""
        self._lidar_durum = msg.data

    def _cb_gudum_modu(self, msg: String):
        """
        §5.3.2 Güdüm modu güncellemesi — gorev_yoneticisi'nden gelir.

        WAYPOINT_TAKIP : GPS+IMU ile belirlenen waypoint'lere Pure Pursuit
                         (+ ENGEL_KACIN modunda basit LiDAR kaçınma-yönü)
        GORSEL_SERVO   : HSV+CSRT kamera güdümü (kamikaze)
        DUR            : Hareketsiz bekle
        """
        self._gudum_modu = msg.data


# ─── Entry point ────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = PIDKontrolcu()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
