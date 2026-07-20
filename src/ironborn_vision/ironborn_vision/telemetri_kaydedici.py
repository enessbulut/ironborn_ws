#!/usr/bin/env python3
"""
telemetri_kaydedici.py — IronBorn USV Telemetri CSV Kaydedici
Şartname Madde 4.2 — Dosya 2 zorunluluğu

CSV alanları (ilk satır header):
  timestamp_epoch, timestamp_human,
  lat, lon,
  speed_ms, heading_deg,
  roll_deg, pitch_deg,
  speed_setpoint, heading_setpoint,
  gorev_durumu

Kayıt frekansı: en az 1 Hz (parametreden ayarlanabilir).
Eksik / geçersiz veriler 0.0 olarak yazılır (None yasak).
"""
import csv
import json
import math
import os
from datetime import datetime

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, Imu


# Şartname Madde 4.2 — header satırı (sabit sıra değiştirilmemeli)
_CSV_HEADER = [
    'timestamp_epoch',
    'timestamp_human',
    'lat',
    'lon',
    'speed_ms',
    'heading_deg',
    'roll_deg',
    'pitch_deg',
    'speed_setpoint',
    'heading_setpoint',
    'gorev_durumu',
]


# ─── Saf yardımcı fonksiyon ──────────────────────────────────────────────────

def quat_euler(x: float, y: float, z: float, w: float):
    """
    Quaternion'u Euler açılarına dönüştürür (radyan → derece).

    Şartname Madde 4.2 formülü (tf_transformations bağımlılığı olmadan):
      roll    = atan2(2(qw·qx + qy·qz),  1 − 2(qx² + qy²))
      pitch   = asin (2(qw·qy − qz·qx))
      heading = atan2(2(qw·qz + qx·qy),  1 − 2(qy² + qz²))

    Args:
        x, y, z, w: Quaternion bileşenleri

    Returns:
        (roll_deg, pitch_deg, heading_deg): derece cinsinden üçlü
    """
    # Roll — x ekseni dönüşü
    t0   = 2.0 * (w * x + y * z)
    t1   = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(t0, t1)

    # Pitch — y ekseni dönüşü (gimbal lock koruması: [-1, 1])
    t2    = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(t2)

    # Heading / Yaw — z ekseni dönüşü
    t3      = 2.0 * (w * z + x * y)
    t4      = 1.0 - 2.0 * (y * y + z * z)
    heading = math.atan2(t3, t4)

    return math.degrees(roll), math.degrees(pitch), math.degrees(heading)


# ─── Node ───────────────────────────────────────────────────────────────────

class TelemetriKaydedici(Node):
    """
    Şartname Madde 4.2 — Dosya 2 uyumlu telemetri CSV kaydedicisi.

    Tüm sensör ve görev verilerini kayit_hz frekansta zaman damgalı
    CSV dosyasına yazar. Her node oturumunda benzersiz dosya oluşturulur.
    Eksik veri alanlarında 0.0 yazılır; None hiçbir zaman CSV'ye girmez.
    Node kapanırken dosya güvenle kapatılır ve toplam satır logu yazılır.
    """

    def __init__(self):
        super().__init__('telemetri_kaydedici')

        # ── Parametreler ──────────────────────────────────────────────────
        self.declare_parameter('kayit_hz',      1.0)
        self.declare_parameter('kayit_klasoru', '~/ironborn_ws/data/')
        self.declare_parameter('dosya_on_ek',   'telemetri')

        hz         = self.get_parameter('kayit_hz').value
        klasor_ham = self.get_parameter('kayit_klasoru').value
        on_ek      = self.get_parameter('dosya_on_ek').value

        # ── Kayıt klasörü ve dosya adı ────────────────────────────────────
        klasor = os.path.expanduser(klasor_ham)
        os.makedirs(klasor, exist_ok=True)

        damga            = datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
        dosya_adi        = f'{on_ek}_{damga}.csv'
        self._dosya_yolu = os.path.join(klasor, dosya_adi)

        # ── CSV dosyasını aç, header yaz ─────────────────────────────────
        self._dosya  = open(self._dosya_yolu, 'w', newline='', encoding='utf-8')
        self._yazar  = csv.writer(self._dosya)
        self._yazar.writerow(_CSV_HEADER)   # Şartname: ilk satır header
        self._dosya.flush()
        self._satir: int = 0

        # ── Sensör snapshot'ları (eksik veri → 0.0) ───────────────────────
        self._lat:  float = 0.0
        self._lon:  float = 0.0

        self._speed:   float = 0.0    # yer hızı (odometry'den)
        self._heading: float = 0.0    # başlık açısı (odometry quaternion)
        self._roll:    float = 0.0    # IMU'dan
        self._pitch:   float = 0.0    # IMU'dan

        self._speed_setpoint:   float = 0.0   # cmd_vel.linear.x
        self._heading_setpoint: float = 0.0   # pid/durum JSON'dan

        self._gorev_durumu: str = 'BILINMIYOR'

        # ── Subscriberlar ─────────────────────────────────────────────────
        self.create_subscription(NavSatFix, '/ironborn/navsat',         self._cb_navsat,     10)
        # KTR §5.3.3: EKF/SLAM füzyonu çıktısını kullan
        self.create_subscription(Odometry,  '/ironborn/slam/konum',    self._cb_odom,       10)
        self.create_subscription(Imu,       '/ironborn/imu',            self._cb_imu,        10)
        self.create_subscription(Twist,     '/cmd_vel',                 self._cb_cmd_vel,    10)
        self.create_subscription(String,    '/ironborn/pid/durum',      self._cb_pid_durum,  10)
        self.create_subscription(String,    '/ironborn/gorev/durum',    self._cb_gorev_durum,10)

        # ── Kayıt timer (en az 1 Hz — Şartname zorunluluğu) ──────────────
        self.create_timer(1.0 / hz, self._kaydet)

        self.get_logger().info(f'Telemetri kaydı başladı: {self._dosya_yolu}')

    # ════════════════════════════════════════════════════════════════════════
    # KAYIT DÖNGÜSÜ
    # ════════════════════════════════════════════════════════════════════════

    def _kaydet(self):
        """
        1 Hz kayıt timer callback.

        Mevcut snapshot değerlerini tek CSV satırına yazar.
        Tüm sayısal değerler sabit noktalı formatlıdır.
        Her 10 satırda bir flush yapılarak diske yazım güvence altına alınır.
        """
        simdi  = datetime.now()
        epoch  = simdi.timestamp()
        insan  = simdi.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]   # milisaniye hassasiyeti

        satir = [
            f'{epoch:.3f}',
            insan,
            f'{self._lat:.7f}',
            f'{self._lon:.7f}',
            f'{self._speed:.3f}',
            f'{self._heading:.2f}',
            f'{self._roll:.3f}',
            f'{self._pitch:.3f}',
            f'{self._speed_setpoint:.3f}',
            f'{self._heading_setpoint:.2f}',
            self._gorev_durumu,
        ]

        self._yazar.writerow(satir)
        self._satir += 1

        # Her 10 satırda diske zorla yaz (olası çöküşe karşı)
        if self._satir % 10 == 0:
            self._dosya.flush()

    # ════════════════════════════════════════════════════════════════════════
    # TOPIC CALLBACK'LERİ
    # ════════════════════════════════════════════════════════════════════════

    def _cb_navsat(self, msg: NavSatFix):
        """
        GPS callback: konum (lat, lon) günceller.

        Şartname Madde 4.2: "Konum (lat, lon)" zorunlu alanı.
        Geçersiz fix (status < 0) durumunda son geçerli değer korunur.
        """
        if msg.status.status >= 0:
            self._lat = msg.latitude
            self._lon = msg.longitude

    def _cb_odom(self, msg: Odometry):
        """
        Odometri callback: yer hızı ve başlık açısı günceller.

        Şartname: "Hız (yer hızı)" ve "Yönelim açıları (heading)".
        Yer hızı = sqrt(vx² + vy²) — sadece linear.x de kullanılabilir
        ama katamaran yan hız üretebileceğinden Öklid normu tercih edildi.
        Heading, pose quaternion'dan quat_euler() ile hesaplanır.
        """
        self._speed = math.hypot(
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y,
        )
        q = msg.pose.pose.orientation
        _, _, self._heading = quat_euler(q.x, q.y, q.z, q.w)

    def _cb_imu(self, msg: Imu):
        """
        IMU callback: roll ve pitch açılarını günceller.

        Şartname: "Yönelim açıları (roll, pitch)".
        IMU quaternion'dan quat_euler() ile dönüşüm yapılır.
        Heading IMU'dan alınmaz; odometry pose'u daha kararlıdır.
        """
        q = msg.orientation
        self._roll, self._pitch, _ = quat_euler(q.x, q.y, q.z, q.w)

    def _cb_cmd_vel(self, msg: Twist):
        """
        cmd_vel callback: hız set noktasını günceller.

        Şartname: "Hız set pointi".
        Motora gönderilen komutun anlık değeri kaydedilir.
        """
        self._speed_setpoint = msg.linear.x

    def _cb_pid_durum(self, msg: String):
        """
        PID durum callback: heading set noktasını günceller.

        Şartname: "Yön set pointi".
        /ironborn/pid/durum JSON'undan 'hedef_yaw_deg' alanı okunur.
        JSON hatalıysa veya alan yoksa son geçerli değer korunur.

        Beklenen JSON formatı (pid_kontrolcu.py çıkışı):
          {"hedef_yaw_deg": 45.0, "mevcut_yaw_deg": 30.0, ...}
        """
        try:
            data = json.loads(msg.data)
            yeni = data.get('hedef_yaw_deg')
            if yeni is not None:
                self._heading_setpoint = float(yeni)
        except (json.JSONDecodeError, TypeError, ValueError):
            pass

    def _cb_gorev_durum(self, msg: String):
        """Görev yöneticisi durum snapshot'ı — CSV'de ek bağlam sağlar."""
        self._gorev_durumu = msg.data if msg.data else 'BILINMIYOR'

    # ════════════════════════════════════════════════════════════════════════
    # KAPATMA
    # ════════════════════════════════════════════════════════════════════════

    def kapat(self):
        """
        Node kapatılırken CSV dosyasını güvenle kapatır.

        destroy_node() öncesinde main() tarafından çağrılır.
        Şartname: "Node kapanırken kaydedilen satır sayısını logla."
        """
        if hasattr(self, '_dosya') and not self._dosya.closed:
            self._dosya.flush()
            self._dosya.close()
            self.get_logger().info(
                f'Kaydedilen satır: {self._satir} | Dosya: {self._dosya_yolu}'
            )


# ─── Entry point ────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = TelemetriKaydedici()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.kapat()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
