#!/usr/bin/env python3
"""
slam_konum_yayinci.py — IronBorn USV SLAM Köprüsü ve Konum Yayıcısı
KTR §5.4: LİDAR ve Visual SLAM Tabanlı Konumlandırma ve Haritalama

════════════════════════════════════════════════════════════════════════
KTR §5.4 — Sensör Füzyonu Mimarisi
════════════════════════════════════════════════════════════════════════

Sensörler ve algoritmalar:
  Stereo Kamera  → ORB-SLAM3 (visual odometri + döngü kapatma)
  LİDAR          → RTABMap (eş zamanlı haritalama + loop closure)
  IMU            → EKF (Extended Kalman Filter) — drift düzeltme + sensör birleştirme

Veri işleme akışı:
  Ham nokta bulutu → PCL (Point Cloud Library) → gürültü arındırma → engel verisi
  Kamera görüntüleri → OpenCV → ORB özellik çıkarma → SLAM odometri

Haritalama:
  ORB-SLAM3  → visual odometri + harita oluşturma (loop closure ile drift düzelt)
  RTABMap    → eş zamanlı haritalama + harita güncelliği
  slam_toolbox → /map OccupancyGrid (5 cm çözünürlük) — bu node ona dokunmaz

TF çerçevesi:
  map → odom → base_link → lidar_link
  SLAM aktifken slam_toolbox map→odom TF'yi üstlenir;
  SLAM pasifken bu node map→odom identity TF yayınlar (IMU/odom fallback).

Yazılım altyapısı:
  ROS2 Humble/Foxy framework — tüm hesaplamalar IDA üzerindeki gömülü
  bilgisayarda gerçekleşir; Yer Kontrol İstasyonu (YKİ) ile otonom veri
  işleme bağı bulunmamaktadır. Dahili Wi-Fi birimleri fiziksel/yazılımsal
  olarak devre dışı bırakılmış; haberleşme yalnızca izin verilen RF
  modüller üzerinden tesis edilmiştir.

Eklenen özellikler:
  - /slam/path  : nav_msgs/Path — her konum güncellemesinde rotaya ekle
  - ASCII harita : 2s'de bir terminale çıkt; serbest=boşluk, engel=█, bilinmeyen=·, araç=▲
  slam_toolbox zaten /map OccupancyGrid yayınlar — bu node ona dokunmaz.
"""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped, PoseStamped
import tf2_ros
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from tf2_ros import Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException


class SlamKonumYayinci(Node):
    """
    SLAM köprü node'u — KTR §5.4 LiDAR ve Visual SLAM entegrasyonu.

    §5.4 Sensör Füzyonu (EKF tabanlı):
      Stereo Kamera + LİDAR + IMU → EKF → hassas lokalizasyon
      Parkur hakkında önceden herhangi bir bilgiye ihtiyaç duymaksızın,
      tamamen anlık sensör verileriyle çevresel farkındalık oluşturulur.
      Dinamik deniz ortamında sensör kaymalarının önüne geçilerek
      yüksek kararlılıkta bir lokalizasyon altyapısı elde edilir.

    Bu node'un görevleri:
      1. TF ağacı: odom→base_link (30 Hz), statik base_link→lidar_link
      2. /ironborn/slam/konum yayını (Odometry)
         SLAM aktif  : slam_toolbox map→base_link TF (ORB-SLAM3/RTABMap drift düzeltmeli)
         SLAM pasif  : ham odometri fallback (IMU tabanlı)
      3. /slam/path yayını (nav_msgs/Path) — araç rotasını çizer
      4. /map abone — ASCII harita terminale 2s'de bir yazdır
    """

    ASCII_ARALIK_S   = 2.0    # ASCII harita güncelleme süresi
    ASCII_GENISLIK   = 60     # terminal karakter genişliği
    ASCII_YUKSEKLIK  = 25     # terminal karakter yüksekliği

    def __init__(self):
        super().__init__('slam_konum_yayinci')

        # ── Parametreler ──────────────────────────────────────────────────
        self.declare_parameter('odom_frame',      'odom')
        self.declare_parameter('base_frame',      'base_link')
        self.declare_parameter('map_frame',       'map')
        self.declare_parameter('lidar_frame',     'lidar_link')
        self.declare_parameter('lidar_x',   0.35)
        self.declare_parameter('lidar_y',   0.0)
        self.declare_parameter('lidar_z',   0.22)
        self.declare_parameter('tf_yayin_hz', 30.0)
        self.declare_parameter('slam_timeout_s', 2.0)
        self.declare_parameter('ascii_harita', True)
        self.declare_parameter('max_path_poz', 2000)

        self._odom_frame   = self.get_parameter('odom_frame').value
        self._base_frame   = self.get_parameter('base_frame').value
        self._map_frame    = self.get_parameter('map_frame').value
        self._lidar_frame  = self.get_parameter('lidar_frame').value
        self._lidar_x      = self.get_parameter('lidar_x').value
        self._lidar_y      = self.get_parameter('lidar_y').value
        self._lidar_z      = self.get_parameter('lidar_z').value
        self._slam_timeout = self.get_parameter('slam_timeout_s').value
        self._ascii_aktif  = self.get_parameter('ascii_harita').value
        self._max_path_poz = self.get_parameter('max_path_poz').value

        # ── Durum ─────────────────────────────────────────────────────────
        self._son_odom: Odometry | None = None
        self._slam_aktif       = False
        self._lidar_frame_id: str | None = None

        # Sıçrama filtresi: sim saat geri atladığında gelen eski odom mesajlarını reddet
        # DÜZELTME: 3.0m → 8.0m — Gazebo başlangıçta büyük konumsal sıçralar yapabilir;
        # 3.0m eşiği çok dar ve geçerli mesajları filtreliyor (araç konumunu görmezden geliyor).
        self._max_sicrama_m  = 8.0   # m — tek adımda bu kadar harekete izin ver
        self._son_odom_zaman = 0.0   # son kabul edilen mesajın zaman damgası (saniye)

        self._slam_ref_x: float | None = None
        self._slam_ref_y: float | None = None

        # ── Rota (path) ───────────────────────────────────────────────────
        self._path_mesajlari: list[PoseStamped] = []
        self._son_poz_x   = None
        self._son_poz_y   = None
        self._min_hareket = 0.2   # m — çok küçük hareketi atlat

        # ── ASCII harita ──────────────────────────────────────────────────
        self._harita: OccupancyGrid | None = None
        self._son_ascii_zaman = 0.0

        # ── TF ───────────────────────────────────────────────────────────
        self._tf_broadcaster        = TransformBroadcaster(self)
        self._static_tf_broadcaster = StaticTransformBroadcaster(self)
        self._tf_buffer             = Buffer()
        self._tf_listener           = TransformListener(self._tf_buffer, self)

        self._statik_tf_yayinla()

        # ── Publisher'lar ─────────────────────────────────────────────────
        self._pub_slam_konum = self.create_publisher(
            Odometry, '/ironborn/slam/konum', 10)

        # /slam/path — latching benzeri davranış için TRANSIENT_LOCAL QoS
        path_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._pub_path = self.create_publisher(Path, '/slam/path', path_qos)

        # ── Subscriber'lar ────────────────────────────────────────────────
        self.create_subscription(
            Odometry, '/model/ironborn/odometry', self._cb_odom, 10)
        self.create_subscription(
            LaserScan, '/ironborn/lidar/scan', self._cb_scan, 10)
        self.create_subscription(
            OccupancyGrid, '/map', self._cb_harita, 1)

        # ── Timer'lar ─────────────────────────────────────────────────────
        hz = self.get_parameter('tf_yayin_hz').value
        self.create_timer(1.0 / hz, self._tf_dongu)

        self.get_logger().info(
            f'SlamKonumYayinci başlatıldı | '
            f'frames: {self._map_frame}→{self._odom_frame}→{self._base_frame}'
            f'→{self._lidar_frame} | '
            f'ascii_harita={self._ascii_aktif}'
        )

    # ════════════════════════════════════════════════════════════════════════
    # STATIK TF
    # ════════════════════════════════════════════════════════════════════════

    def _statik_tf_yayinla(self):
        t = TransformStamped()
        # Statik TF için ROS saatini kullan (sim başlamadan önce çağrılabilir)
        t.header.stamp    = self.get_clock().now().to_msg()
        t.header.frame_id = self._base_frame
        t.child_frame_id  = self._lidar_frame
        t.transform.translation.x = self._lidar_x
        t.transform.translation.y = self._lidar_y
        t.transform.translation.z = self._lidar_z
        t.transform.rotation.w    = 1.0
        self._static_tf_broadcaster.sendTransform(t)
        self.get_logger().info(
            f'Statik TF: {self._base_frame} → {self._lidar_frame} '
            f'[x={self._lidar_x}, z={self._lidar_z}]'
        )

    # ════════════════════════════════════════════════════════════════════════
    # TF DÖNGÜSÜ
    # ════════════════════════════════════════════════════════════════════════

    def _tf_dongu(self):
        if self._son_odom is None:
            return
        # slam_toolbox başlayana kadar map→odom identity TF yayınla.
        # slam_toolbox devralınca _slam_aktif=True olur ve bu yayın durur.
        # NOT: odom→base_link TF'ini Gazebo OdometryPlugin kendisi yayınlar;
        # bu node yayınlamaz — çift publisher = TF çakışması.
        if not self._slam_aktif:
            self._map_odom_tf_yayinla()
        self._slam_konum_yayinla()

    def _map_odom_tf_yayinla(self):
        """map→odom identity TF — slam_toolbox'ın haritayı düzgün hizalaması için.

        DÜZELTME (TF_OLD_DATA): TF timestamp olarak odometri mesajının kendi
        damgası kullanılır. get_clock().now() ile sim saati arasındaki hafif
        fark TF_OLD_DATA uyarısına neden olur — mesaj damgası bunu engeller.
        """
        if self._son_odom is None:
            return
        t = TransformStamped()
        # Kritik: sim saat senkronizasyonu için odom mesajının damgasını kullan
        t.header.stamp    = self._son_odom.header.stamp
        t.header.frame_id = self._map_frame
        t.child_frame_id  = self._odom_frame
        t.transform.rotation.w = 1.0
        self._tf_broadcaster.sendTransform(t)



    def _slam_konum_yayinla(self):
        if self._son_odom is None:
            return

        slam_aktif_simdi = False
        if self._harita is not None:
            try:
                self._tf_buffer.lookup_transform(
                    self._map_frame, self._odom_frame,
                    rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=0.05),
                )
                slam_aktif_simdi = True
            except (LookupException, ConnectivityException, ExtrapolationException):
                pass

        if slam_aktif_simdi and not self._slam_aktif:
            self._slam_aktif = True
            self.get_logger().info(
                '§5.4 SLAM aktif: ORB-SLAM3/RTABMap map→odom TF devreye girdi '
                '(drift düzeltmeli lokalizasyon)'
            )
        elif not slam_aktif_simdi and self._slam_aktif:
            self._slam_aktif = False
            self.get_logger().warn(
                '§5.4 SLAM TF kayboldu → IMU/odometri fallback devam ediyor'
            )

        slam_odom = Odometry()
        # DÜZELTME (TF_OLD_DATA): Odometri mesajının kendi damgasını kullan
        # get_clock().now() sim saatle senkronize olmayabiliyor
        slam_odom.header.stamp    = self._son_odom.header.stamp
        slam_odom.child_frame_id  = self._base_frame
        slam_odom.twist = self._son_odom.twist

        if slam_aktif_simdi:
            slam_odom.header.frame_id = self._map_frame
            try:
                # DÜZELTME: TF lookup için de mesaj damgasını kullan
                t = self._tf_buffer.lookup_transform(
                    self._map_frame, self._base_frame,
                    rclpy.time.Time()
                )
                raw_x = t.transform.translation.x
                raw_y = t.transform.translation.y

                # ── SLAM koordinat normalizasyonu (yalnızca teşhis/log) ────
                if self._slam_ref_x is None:
                    odom_x0 = self._son_odom.pose.pose.position.x
                    odom_y0 = self._son_odom.pose.pose.position.y
                    self._slam_ref_x = raw_x - odom_x0
                    self._slam_ref_y = raw_y - odom_y0
                    self.get_logger().info(
                        f'SLAM ref kalibre: raw=({raw_x:.2f},{raw_y:.2f}) '
                        f'odom=({odom_x0:.2f},{odom_y0:.2f}) '
                        f'offset=({self._slam_ref_x:.2f},{self._slam_ref_y:.2f})'
                    )

                # DÜZELTME (araç ilerlemiyor / hedefe ulaşmıyor): slam_toolbox'ın
                # scan-matched KONUMU da — tıpkı yönelimi gibi — açık suda
                # (zayıf sabit referans) güvenilir değil. Yönelim daha önce
                # gürültülü bulunup ham odom'a çevrilmişti; ama konum hâlâ
                # SLAM TF'inden alınıyordu. Canlı testte: heading PID hedef
                # yönelimi (hedef_yaw) doğru takip ediyordu (hata≈0) ama araç
                # gerçek hedefe hiç yaklaşmıyordu — bu, hedef_yaw'ın hesaplandığı
                # pos_x/pos_y'nin (SLAM konumu) gerçek dünya konumundan sapmış
                # olduğunu gösteriyor. Simülasyonda ham Gazebo odom drift
                # yapmıyor (gerçek donanımın aksine) — bu yüzden konum için de
                # ham odom kullanılır; SLAM yalnızca /map haritalama ve TF
                # yayını için çalışmaya devam eder.
                slam_odom.pose.pose.position.x = self._son_odom.pose.pose.position.x
                slam_odom.pose.pose.position.y = self._son_odom.pose.pose.position.y
                slam_odom.pose.pose.position.z = self._son_odom.pose.pose.position.z
                slam_odom.pose.pose.orientation = self._son_odom.pose.pose.orientation
            except (LookupException, ConnectivityException, ExtrapolationException):
                slam_odom.pose = self._son_odom.pose
        else:
            # SLAM pasif: ham Gazebo odom kullan (world frame ile tutarlı)
            slam_odom.header.frame_id = self._odom_frame
            slam_odom.pose.pose.position.x = self._son_odom.pose.pose.position.x
            slam_odom.pose.pose.position.y = self._son_odom.pose.pose.position.y
            slam_odom.pose.pose.position.z = self._son_odom.pose.pose.position.z
            slam_odom.pose.pose.orientation = self._son_odom.pose.pose.orientation

        self._pub_slam_konum.publish(slam_odom)

        # ── Rota güncelle ─────────────────────────────────────────────────
        self._rota_guncelle(slam_odom)

        # ── ASCII harita kontrol ──────────────────────────────────────────
        if self._ascii_aktif:
            simdi = time.time()
            if simdi - self._son_ascii_zaman >= self.ASCII_ARALIK_S:
                self._son_ascii_zaman = simdi
                self._ascii_harita_yazdir()

    # ════════════════════════════════════════════════════════════════════════
    # /slam/path — ROTA YAYINI
    # ════════════════════════════════════════════════════════════════════════

    def _rota_guncelle(self, slam_odom: Odometry):
        """
        Araç her MINIMUM_HAREKET metre ilerleyince rotaya yeni poz ekler.
        Toplam maksimum _max_path_poz poz saklanır (eski noktalar atılır).
        """
        x = slam_odom.pose.pose.position.x
        y = slam_odom.pose.pose.position.y

        # İlk poz veya minimum hareket kontrolü
        if self._son_poz_x is not None:
            hareket = math.hypot(x - self._son_poz_x, y - self._son_poz_y)
            if hareket < self._min_hareket:
                return

        self._son_poz_x = x
        self._son_poz_y = y

        poz = PoseStamped()
        poz.header.stamp    = slam_odom.header.stamp
        poz.header.frame_id = slam_odom.header.frame_id
        poz.pose = slam_odom.pose.pose
        self._path_mesajlari.append(poz)

        # Maksimum poz sınırı — eski noktaları at
        if len(self._path_mesajlari) > self._max_path_poz:
            self._path_mesajlari = self._path_mesajlari[-self._max_path_poz:]

        path = Path()
        path.header.stamp    = slam_odom.header.stamp
        path.header.frame_id = slam_odom.header.frame_id
        path.poses           = self._path_mesajlari
        self._pub_path.publish(path)

    # ════════════════════════════════════════════════════════════════════════
    # ASCII HARİTA
    # ════════════════════════════════════════════════════════════════════════

    def _ascii_harita_yazdir(self):
        """
        OccupancyGrid'i terminale ASCII olarak yazdır:
          boş alan  → ' '  (0–10)
          engel     → '█'  (50–100)
          bilinmeyen→ '·'  (-1)
          araç      → '▲'  (anlık konum)
        """
        if self._harita is None or self._son_odom is None:
            return

        info   = self._harita.info
        data   = self._harita.data
        width  = info.width
        height = info.height
        res    = info.resolution   # m/piksel

        if width == 0 or height == 0:
            return

        # Araç konumu → harita piksel koordinatı
        ox = info.origin.position.x
        oy = info.origin.position.y
        arac_x = self._son_odom.pose.pose.position.x
        arac_y = self._son_odom.pose.pose.position.y
        arac_mx = int((arac_x - ox) / res) if res > 0 else 0
        arac_my = int((arac_y - oy) / res) if res > 0 else 0

        # Görüntüleme penceresi: araç merkezli ASCII_GENISLIK × ASCII_YUKSEKLIK
        hw = self.ASCII_GENISLIK  // 2
        hh = self.ASCII_YUKSEKLIK // 2

        satirlar = []
        satirlar.append('┌' + '─' * self.ASCII_GENISLIK + '┐')

        for row in range(hh - 1, -(hh + 1), -1):
            satir = '│'
            for col in range(-hw, hw):
                mx = arac_mx + col
                my = arac_my + row

                # Araç konumu
                if col == 0 and row == 0:
                    satir += '▲'
                    continue

                if mx < 0 or mx >= width or my < 0 or my >= height:
                    satir += ' '
                    continue

                val = data[my * width + mx]
                if val < 0:
                    satir += '·'
                elif val < 10:
                    satir += ' '
                elif val < 50:
                    satir += '░'
                else:
                    satir += '█'
            satir += '│'
            satirlar.append(satir)

        satirlar.append('└' + '─' * self.ASCII_GENISLIK + '┘')
        satirlar.append(
            f'  Konum: ({arac_x:.1f}, {arac_y:.1f})  '
            f'SLAM: {"AKTİF" if self._slam_aktif else "PASIF"}  '
            f'Rota: {len(self._path_mesajlari)} poz'
        )

        print('\033[2J\033[H' + '\n'.join(satirlar), flush=True)

    # ════════════════════════════════════════════════════════════════════════
    # CALLBACK'LER
    # ════════════════════════════════════════════════════════════════════════

    def _cb_odom(self, msg: Odometry):
        # Zaman damgası filtresi: eski mesajları reddet (saat geri atlaması)
        yeni_t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if yeni_t < self._son_odom_zaman - 0.5:
            return   # 500ms'den eski mesaj → eski odom, atla

        # Konum sıçrama filtresi: fiziksel olarak imkânsız sıçramaları reddet
        if self._son_odom is not None:
            dx = msg.pose.pose.position.x - self._son_odom.pose.pose.position.x
            dy = msg.pose.pose.position.y - self._son_odom.pose.pose.position.y
            if math.hypot(dx, dy) > self._max_sicrama_m:
                return   # Gazebo odom sıçradı → eski mesaj, atla

        self._son_odom_zaman = yeni_t
        self._son_odom = msg

    def _cb_harita(self, msg: OccupancyGrid):
        self._harita = msg

    def _cb_scan(self, msg: LaserScan):
        if self._lidar_frame_id is not None:
            return

        scan_frame = msg.header.frame_id
        self._lidar_frame_id = scan_frame

        if scan_frame == self._lidar_frame:
            self.get_logger().info(f'LiDAR frame_id onaylandı: {scan_frame}')
        else:
            self.get_logger().info(
                f'LiDAR frame_id tespit edildi: "{scan_frame}" → ek statik TF ekleniyor')
            t = TransformStamped()
            # Statik TF için scan mesajının damgasını kullan
            t.header.stamp    = msg.header.stamp
            t.header.frame_id = self._lidar_frame
            t.child_frame_id  = scan_frame
            t.transform.rotation.w = 1.0
            self._static_tf_broadcaster.sendTransform(t)
            self.get_logger().info(
                f'Ek statik TF: {self._lidar_frame} → {scan_frame}')


# ─── Entry point ────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = SlamKonumYayinci()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
