#!/usr/bin/env python3
"""
sistem_saglik_kontrolu.py — IronBorn Sistem Sağlık Kontrolcüsü
TEKNOFEST 2026 İDA Yarışması

Başlangıçta ve çalışma sırasında:
  - Tüm kritik node'ların ayakta olduğunu doğrular
  - Her node'un ilgili topic'ine veri gelip gelmediğini kontrol eder
  - LiDAR için minimum nokta sayısı ve frekans takibi yapar
  - Eksik bileşen varsa açıkça bildirir, sistemi başlatmaz
  - Tüm kontroller geçince terminal'e "SİSTEM HAZIR" yazar

Kullanım:
  ros2 run ironborn_vision sistem_saglik_kontrolu
"""
import math
import time
from typing import Dict, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String, Bool
from sensor_msgs.msg import Image, LaserScan, NavSatFix, Imu
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped


# ─── Kritik bileşen tanımları ────────────────────────────────────────────────

# (topic, mesaj tipi, beklenen min Hz, açıklama)
# (topic, mesaj tipi, beklenen min Hz, açıklama, opsiyonel_mi)
# opsiyonel=True → eksik olsa bile "SİSTEM HAZIR" engellemez
KRITIK_TOPICLER = [
    ('/ironborn/camera/image_raw',       Image,         10.0,  'Kamera',           False),
    ('/ironborn/lidar/scan',             LaserScan,      5.0,  'LiDAR',            False),
    ('/ironborn/navsat',                 NavSatFix,      1.0,  'GPS',              False),
    ('/ironborn/imu',                    Imu,           10.0,  'IMU',              False),
    ('/ironborn/slam/konum',             Odometry,       5.0,  'SLAM Konum',       False),
    # /map yalnızca slam:=true ile gelir; opsiyonel işaretle
    ('/map',                             OccupancyGrid,  0.5,  'SLAM Harita',      True),
    # Event-driven topic'ler — sabit Hz yayın yapmaz, varlığı yeterli
    ('/ironborn/duba/sari_engel',        String,         0.1,  'Duba Tespiti',     False),
    ('/ironborn/gorev/durum',            String,         2.0,  'Görev Yöneticisi', False),
    ('/ironborn/pid/durum',              String,         5.0,  'PID Kontrolcü',    False),
    ('/ironborn/nav/hedef_ulasildi',     Bool,           0.1,  'Waypoint Nav',     False),
    ('/cmd_vel',                         None,           5.0,  'Motor Sürücü',     False),
]

# LiDAR kalite eşikleri
LIDAR_MIN_NOKTA_SAYISI = 50    # scan başına minimum nokta
LIDAR_MIN_HZ           = 4.0   # minimum scan frekansı (Hz)


class TopicDurum:
    """Bir topic için anlık durum kaydı."""

    def __init__(self, topic: str, aciklama: str, min_hz: float, opsiyonel: bool = False):
        self.topic       = topic
        self.aciklama    = aciklama
        self.min_hz      = min_hz
        self.opsiyonel   = opsiyonel    # True → hazır kontrolüne dahil edilmez
        self.son_mesaj   = None         # son gelen mesaj zamanı
        self.mesaj_say   = 0            # toplam mesaj sayısı
        self.pencere_say = 0            # son penceredeki mesaj sayısı
        self.aktif       = False
        self.hiz_ok      = False


class SistemSaglikKontrolcu(Node):
    """
    Tüm kritik bileşenleri izleyen ve "SİSTEM HAZIR" çıkışı veren node.
    """

    KONTROL_HZ    = 1.0     # ana kontrol döngüsü
    PENCERE_S     = 3.0     # Hz hesaplama penceresi (saniye)
    HAZIR_SURE    = 5.0     # tüm bileşenler bu kadar süre aktifse "hazır" say

    def __init__(self):
        super().__init__('sistem_saglik_kontrolu')

        self._durumlar: Dict[str, TopicDurum] = {}
        self._lidar_nokta_sayisi  = 0
        self._lidar_scan_sayisi   = 0
        self._lidar_son_pencere   = 0.0  # Will be initialized in first loop/callback
        self._lidar_hz            = 0.0
        self._lidar_nokta_uyari   = False

        self._hazir      = False
        self._hazir_basl = None     # tüm bileşenlerin ilk kez aktif olduğu an
        self._baslangic  = 0.0  # Will be initialized in first loop/callback

        # Her topic için durum nesnesi + subscriber yarat
        for topic, tip, min_hz, aciklama, opsiyonel in KRITIK_TOPICLER:
            durum = TopicDurum(topic, aciklama, min_hz, opsiyonel)
            self._durumlar[topic] = durum

            if tip is None:
                # cmd_vel için özel tip
                from geometry_msgs.msg import Twist as TipTwist
                self.create_subscription(
                    TipTwist, topic,
                    lambda msg, t=topic: self._cb_genel(t),
                    10,
                )
            else:
                if topic == '/ironborn/lidar/scan':
                    self.create_subscription(
                        LaserScan, topic, self._cb_lidar, 10)
                else:
                    self.create_subscription(
                        tip, topic,
                        lambda msg, t=topic: self._cb_genel(t),
                        10,
                    )

        self.create_timer(1.0 / self.KONTROL_HZ, self._dongu)

        self.get_logger().info(
            '─── Sistem Sağlık Kontrolcüsü Başlatıldı ───\n'
            f'  İzlenen bileşen: {len(self._durumlar)}\n'
            f'  Hazır eşiği    : tüm bileşenler {self.HAZIR_SURE:.0f}s aktif\n'
            '─────────────────────────────────────────────'
        )

    # ════════════════════════════════════════════════════════════════════════
    # CALLBACK'LER
    # ════════════════════════════════════════════════════════════════════════

    def _get_sim_time(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _cb_genel(self, topic: str):
        """Herhangi bir topic'ten mesaj gelince çağrılır."""
        if topic in self._durumlar:
            d = self._durumlar[topic]
            simdi = self._get_sim_time()
            d.son_mesaj = simdi
            d.mesaj_say += 1
            d.pencere_say += 1
            d.aktif = True

    def _cb_lidar(self, msg: LaserScan):
        """LiDAR callback: nokta sayısı ve frekans kontrolü."""
        self._cb_genel('/ironborn/lidar/scan')

        # Nokta sayısı = sonsuz olmayan range değeri sayısı
        gecerli = sum(1 for r in msg.ranges if math.isfinite(r) and r > 0)
        self._lidar_nokta_sayisi = gecerli
        self._lidar_scan_sayisi += 1

        # Uyarı
        if gecerli < LIDAR_MIN_NOKTA_SAYISI:
            if not self._lidar_nokta_uyari:
                self.get_logger().warn(
                    f'[LiDAR] Nokta sayısı düşük: {gecerli} < '
                    f'{LIDAR_MIN_NOKTA_SAYISI} (beklenen minimum)'
                )
                self._lidar_nokta_uyari = True
        else:
            self._lidar_nokta_uyari = False

    # ════════════════════════════════════════════════════════════════════════
    # ANA DÖNGÜ
    # ════════════════════════════════════════════════════════════════════════

    def _dongu(self):
        """1 Hz kontrol döngüsü: Hz hesapla, durum değerlendir, rapor ver."""
        simdi = self._get_sim_time()
        if self._baslangic == 0.0:
            self._baslangic = simdi
        if self._lidar_son_pencere == 0.0:
            self._lidar_son_pencere = simdi
        pencere = self.PENCERE_S

        # ── Her bileşen için Hz güncelle ──────────────────────────────────
        # Döngü 1 Hz'de çağrılıyor (KONTROL_HZ=1.0), pencere 3s.
        # Bir döngüde pencere_say = son 1s'deki mesaj sayısı.
        # Hz tahmini: pencere_say * KONTROL_HZ
        for d in self._durumlar.values():
            if d.son_mesaj is not None:
                gecen = simdi - d.son_mesaj
                # Son pencere süresi içinde mesaj geldiyse aktif say
                d.aktif = gecen < pencere
                # Hz = (1 döngüde gelen mesaj) * döngü frekansı
                hz_tahmini = d.pencere_say * self.KONTROL_HZ
                d.hiz_ok = hz_tahmini >= d.min_hz
            else:
                d.aktif  = False
                d.hiz_ok = False
            d.pencere_say = 0   # pencereyi sıfırla

        # ── LiDAR Hz hesabı ───────────────────────────────────────────────
        lidar_gecen = simdi - self._lidar_son_pencere
        if lidar_gecen >= pencere:
            self._lidar_hz = self._lidar_scan_sayisi / lidar_gecen
            self._lidar_scan_sayisi = 0
            self._lidar_son_pencere = simdi
            if self._lidar_hz < LIDAR_MIN_HZ and self._lidar_hz > 0:
                self.get_logger().warn(
                    f'[LiDAR] Scan frekansı düşük: {self._lidar_hz:.1f} Hz '
                    f'(beklenen ≥{LIDAR_MIN_HZ} Hz)'
                )

        # ── Eksik bileşen kontrolü ────────────────────────────────────────
        # Opsiyonel topic'ler (örn. /map slam:=false'da yok) hazır kontrolünü engellemez
        eksikler = [
            d for d in self._durumlar.values() if not d.aktif and not d.opsiyonel
        ]
        eksikler_opsiyonel = [
            d for d in self._durumlar.values() if not d.aktif and d.opsiyonel
        ]
        hiz_sorunu = [
            d for d in self._durumlar.values() if d.aktif and not d.hiz_ok
        ]

        # ── Hazır değerlendirmesi ─────────────────────────────────────────
        tumu_aktif = len(eksikler) == 0  # opsiyonel olanlar sayılmaz

        if tumu_aktif:
            if self._hazir_basl is None:
                self._hazir_basl = simdi
            if not self._hazir and (simdi - self._hazir_basl) >= self.HAZIR_SURE:
                self._hazir = True
                self._sistem_hazir_mesaji()
        else:
            self._hazir_basl = None

        # ── Düzenli durum raporu ──────────────────────────────────────────
        gecen_toplam = simdi - self._baslangic
        if int(gecen_toplam) % 5 == 0 or not self._hazir:
            self._durum_raporu(eksikler, hiz_sorunu)

    # ════════════════════════════════════════════════════════════════════════
    # RAPORLAMA
    # ════════════════════════════════════════════════════════════════════════

    def _durum_raporu(self, eksikler, hiz_sorunu):
        if not eksikler and not hiz_sorunu:
            return   # her şey yolunda — sessiz

        satirlar = ['─── Sistem Sağlık Durumu ─────────────────────']
        for d in self._durumlar.values():
            if not d.aktif:
                etiket = '(opsiyonel)' if d.opsiyonel else ''
                satirlar.append(f'  ✗ EKSİK  : {d.aciklama:<22} ({d.topic}) {etiket}')
            elif not d.hiz_ok:
                satirlar.append(
                    f'  ⚠ DÜŞÜK HZ : {d.aciklama:<18} '
                    f'({d.topic}) — beklenen ≥{d.min_hz:.1f} Hz'
                )

        if self._lidar_hz > 0 and self._lidar_hz < LIDAR_MIN_HZ:
            satirlar.append(
                f'  ⚠ LiDAR SCAN Hz={self._lidar_hz:.1f} '
                f'(min {LIDAR_MIN_HZ} Hz)'
            )

        satirlar.append('──────────────────────────────────────────────')
        self.get_logger().warn('\n'.join(satirlar))

    def _sistem_hazir_mesaji(self):
        mesaj = (
            '\n'
            '╔══════════════════════════════════════════╗\n'
            '║          ✓  SİSTEM HAZIR  ✓              ║\n'
            '║  Tüm kritik bileşenler aktif ve sağlıklı ║\n'
            '╚══════════════════════════════════════════╝\n'
            '\n'
            '  Aktif Bileşenler:\n'
        )
        for d in self._durumlar.values():
            mesaj += f'    ✓ {d.aciklama:<22} ({d.topic})\n'
        mesaj += (
            f'\n  LiDAR: nokta={self._lidar_nokta_sayisi} '
            f'hz={self._lidar_hz:.1f}\n'
            '\n  Görevi başlatmak için:\n'
            '    ros2 service call /ironborn/gorev/baslat std_srvs/srv/Trigger\n'
        )
        self.get_logger().info(mesaj)


# ─── Entry point ────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = SistemSaglikKontrolcu()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
